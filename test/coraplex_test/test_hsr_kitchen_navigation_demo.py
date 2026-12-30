"""
Tests for the HSR driving through the rooms of the kitchen environment in MuJoCo.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import ModuleType

import numpy as np
import pytest

from coraplex.exceptions import GoalOutsideEveryRoom
from giskardpy.motion_statechart.tasks.drive_tasks import DifferentialDriveBaseGoal
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.predefined_maps.kitchen_environment import KitchenEnvironment
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Milk,
    TrashCan,
)
from semantic_digital_twin.world_description.geometry import Scale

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

# %% the demo, loaded from its folder


@pytest.fixture(scope="module")
def kitchen_navigation_demo() -> ModuleType:
    """
    The ``demo_in_kitchen`` module, its folder put on the path for the modules it
    imports.
    """
    folder = (
        Path(__file__).parents[2] / "coraplex" / "demos" / "coraplex_hsr_mujoco_demo"
    )
    with pytest.MonkeyPatch.context() as patch:
        patch.syspath_prepend(str(folder))
        specification = importlib.util.spec_from_file_location(
            "hsr_kitchen_navigation_demo", folder / "demo_in_kitchen.py"
        )
        module = importlib.util.module_from_spec(specification)
        patch.setitem(sys.modules, specification.name, module)
        specification.loader.exec_module(module)
    return module


# %% the trash cans in the way


def test_only_the_demo_adds_trash_cans_to_the_kitchen_environment(
    kitchen_navigation_demo,
):
    """
    Other demos share the kitchen environment and rely on its single trash can.
    """
    scene = kitchen_navigation_demo.KitchenNavigationDemonstration().build_scene()
    [shared_trash_can] = (
        KitchenEnvironment()
        .create_world()
        .get_semantic_annotations_by_type(semantic_annotation_type=TrashCan)
    )

    names = {
        trash_can.name.name
        for trash_can in scene.get_semantic_annotations_by_type(
            semantic_annotation_type=TrashCan
        )
    }

    assert names == {
        shared_trash_can.name.name,
        *kitchen_navigation_demo.AddedTrashCan,
    }


# %% driving from room to room


def test_the_hsr_drives_to_the_living_room_and_back_into_the_kitchen(
    kitchen_navigation_demo,
):
    """
    The kitchen and the living room each have a floor of their own, so the HSR only
    arrives at the last goal planned from its start when its path passes from floor to
    floor.
    """
    demonstration = kitchen_navigation_demo.KitchenNavigationDemonstration(
        headless=True
    )
    [robot_at_start] = (
        demonstration.build_simulated_world().get_semantic_annotations_by_type(
            semantic_annotation_type=HSRB
        )
    )
    goal = demonstration.plan_goal_poses(robot=robot_at_start)[-1]

    world = demonstration.run()

    [robot] = world.get_semantic_annotations_by_type(semantic_annotation_type=HSRB)
    base_pose = robot.root.global_pose
    assert (
        np.hypot(float(base_pose.x) - float(goal.x), float(base_pose.y) - float(goal.y))
        <= DifferentialDriveBaseGoal.position_threshold
    )


def test_a_goal_outside_every_room_cannot_be_driven_to(kitchen_navigation_demo):
    """
    Nothing can stand by a goal that lies over no room's floor.
    """
    demonstration = kitchen_navigation_demo.KitchenNavigationDemonstration(
        first_goal_type=Milk
    )
    world = demonstration.build_simulated_world()
    with world.modify_world():
        milk_outside = Milk.create_with_new_body_in_world(
            name="milk_outside",
            world=world,
            scale=Scale(x=0.1, y=0.1, z=0.2),
            world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=-10.0, y=-10.0
            ),
        )
    [robot] = world.get_semantic_annotations_by_type(semantic_annotation_type=HSRB)

    with pytest.raises(GoalOutsideEveryRoom) as raised:
        demonstration.plan_goal_poses(robot=robot)

    assert raised.value.goal is milk_outside
