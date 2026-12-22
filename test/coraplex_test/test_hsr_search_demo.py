"""
The HSR searches the kitchen for the milk in MuJoCo and picks it up without its hand
scraping the furniture.
"""

from __future__ import annotations

# %% imports
import importlib.util
import sys
from collections import defaultdict
from dataclasses import dataclass
from datetime import timedelta
from pathlib import Path
from types import ModuleType

import pytest

from coraplex.demonstrations import RobotDemonstration
from semantic_digital_twin.adapters.multi_sim import MujocoSim
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.semantic_annotations.semantic_annotations import Milk, Wall
from semantic_digital_twin.world import World

from ..pytest_environment import runs_in_continuous_integration

pytestmark = [
    pytest.mark.skipif(
        not runs_in_continuous_integration(), reason="MuJoCo tests only run in CI"
    ),
    pytest.mark.skipif(
        not HSRB.is_description_installed(),
        reason="The description of the HSR is not installed",
    ),
]


# %% contacts of the robot with the scene


class ContactRecordingSimulation(MujocoSim):
    """
    A physics simulation that remembers, for every body of a robot, the bodies of the
    scene it touched after any step.

    .. note:: Not a dataclass, since :class:`MujocoSim` builds itself in its own
        ``__init__``.
    """

    def __init__(
        self,
        *,
        world: World,
        headless: bool,
        robot: AbstractRobot,
        scene_bodies_touched_by: defaultdict[str, set[str]],
    ) -> None:
        """
        :param world: The world the simulation is built from.
        :param headless: Whether the simulation runs without a viewer.
        :param robot: The robot whose contacts are remembered.
        :param scene_bodies_touched_by: Where the contacts are remembered.
        """
        super().__init__(world=world, headless=headless)
        self.robot = robot
        """
        The robot whose contacts are remembered.
        """
        self.scene_bodies_touched_by = scene_bodies_touched_by
        """
        The names of the scene bodies each body of :attr:`robot` touched, by the name of
        the robot's body.
        """

    def step_simulation(self, *, duration: timedelta) -> None:
        """
        :meth:`MujocoSim.step_simulation`, after which the bodies of the scene that
        touch the robot are added to :attr:`scene_bodies_touched_by`.
        """
        super().step_simulation(duration=duration)
        robot_body_names = {body.name.name for body in self.robot.bodies}
        for robot_body_name in robot_body_names:
            touched = self.simulator.get_contact_bodies(
                body_name=robot_body_name, including_children=False
            ).result
            self.scene_bodies_touched_by[robot_body_name] |= touched - robot_body_names


# %% the demonstration, run once


@pytest.fixture(scope="module")
def search_demo() -> ModuleType:
    """
    The ``demo`` module of the HSR search demonstration, its folder put on the path for
    the modules it imports.
    """
    folder = (
        Path(__file__).parents[2] / "coraplex" / "demos" / "coraplex_hsr_search_demo"
    )
    with pytest.MonkeyPatch.context() as patch:
        patch.syspath_prepend(str(folder))
        specification = importlib.util.spec_from_file_location(
            "hsr_search_demo", folder / "demo.py"
        )
        module = importlib.util.module_from_spec(specification)
        patch.setitem(sys.modules, specification.name, module)
        specification.loader.exec_module(module)
    return module


@dataclass(kw_only=True)
class SearchRun:
    """
    A finished run of the search demonstration and what its robot touched.
    """

    demonstration: RobotDemonstration
    """
    The demonstration that ran.
    """

    world: World
    """
    The world the demonstration acted on.
    """

    scene_bodies_touched_by: defaultdict[str, set[str]]
    """
    The names of the scene bodies each body of the robot touched, by the name of the
    robot's body.
    """

    @property
    def robot(self) -> HSRB:
        """
        :return: The HSR that searched.
        """
        [robot] = self.world.get_semantic_annotations_by_type(semantic_annotation_type=HSRB)
        return robot


@pytest.fixture(scope="module")
def search_run(search_demo: ModuleType) -> SearchRun:
    """
    The search demonstration after it ran headless, with the world model seeing, in a
    simulation that remembered what the robot touched.
    """
    demonstration = search_demo.SearchDemonstration(headless=True)
    scene_bodies_touched_by = defaultdict(set)
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(
            demonstration,
            "build_simulation",
            lambda world: ContactRecordingSimulation(
                world=world,
                headless=True,
                robot=world.get_semantic_annotations_by_type(semantic_annotation_type=HSRB)[0],
                scene_bodies_touched_by=scene_bodies_touched_by,
            ),
        )
        world = demonstration.run()
    return SearchRun(
        demonstration=demonstration,
        world=world,
        scene_bodies_touched_by=scene_bodies_touched_by,
    )


# %% the pick-up


def test_the_hsr_lifts_the_milk_off_the_surface_it_found_it_on(
    search_run: SearchRun,
) -> None:
    """
    The milk ends above the top of the surface the search found it on.
    """
    world = search_run.world
    [milk] = world.get_semantic_annotations_by_type(semantic_annotation_type=Milk)
    milk_bottom = (
        milk.root.collision.bounding_box_collection_in_frame(reference_frame=world.root)
        .bounding_box()
        .min_z
    )
    surface_top = (
        search_run.demonstration.search.found_surface.root.collision.bounding_box_collection_in_frame(
            reference_frame=world.root
        )
        .bounding_box()
        .max_z
    )

    assert milk_bottom > surface_top


def test_the_hand_touches_nothing_but_the_milk(search_run: SearchRun) -> None:
    """
    The parked hand starts below the top of the counter; the hand must rise above it
    before it reaches over the edge, rather than scrape the counter, the dishwasher
    handle and the cabinet front on the way.
    """
    [milk] = search_run.world.get_semantic_annotations_by_type(semantic_annotation_type=Milk)
    [arm] = search_run.robot.all_arms

    assert set().union(
        *(
            search_run.scene_bodies_touched_by[body.name.name]
            for body in arm.end_effector.bodies
        )
    ) == {milk.root.name.name}


def test_the_robot_touches_no_wall(search_run: SearchRun) -> None:
    """
    Neither driving through the rooms nor reaching for the milk in front of the wall
    behind the counter brings any part of the robot against a wall.
    """
    wall_body_names = {
        body.name.name
        for wall in search_run.world.get_semantic_annotations_by_type(semantic_annotation_type=Wall)
        for body in wall.bodies
    }

    assert (
        set().union(*search_run.scene_bodies_touched_by.values()) & wall_body_names
        == set()
    )


def test_the_search_counts_only_what_it_sees_in_the_kitchen(
    search_run: SearchRun,
) -> None:
    """
    The demonstration searches the kitchen without taking an object it sees through a
    door in another room for the one it searches.
    """
    assert search_run.demonstration.search.detects_only_in_room
