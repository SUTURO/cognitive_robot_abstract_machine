"""
Tests for welding a body of a simulated world to another, so that it follows that body
whatever its contacts do.
"""

from __future__ import annotations

from datetime import timedelta

import pytest

from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix
from semantic_digital_twin.adapters.multi_sim import MujocoSim
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.exceptions import WeldFailedError, WeldReleaseFailedError
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.geometry import Scale
from semantic_digital_twin.world_description.world_entity import Body

from ...pytest_environment import runs_in_continuous_integration

pytestmark = pytest.mark.skipif(
    not runs_in_continuous_integration(), reason="MuJoCo tests only run in CI"
)

# %% a box beside a hand


@pytest.fixture
def box_beside_a_hand() -> World:
    """
    :return: A world of a hand fixed in the air, turned, and a free box beside and
        below it.
    """
    world = World()
    with world.modify_world():
        world.add_kinematic_structure_entity(Body(name=PrefixedName("map")))
    BodySpecification.box(
        "hand",
        Scale(0.02, 0.02, 0.02),
        parent_T_self=HomogeneousTransformationMatrix.from_xyz_rpy(
            z=1.0, roll=0.5, pitch=0.8, yaw=1.0
        ),
    ).spawn(world)
    BodySpecification.box(
        "box",
        Scale(0.06, 0.04, 0.02),
        parent_T_self=HomogeneousTransformationMatrix.from_xyz_rpy(
            x=0.1, y=0.05, z=0.95, roll=0.2, yaw=0.3
        ),
        connection_specification=Connection6DoFSpecification(),
    ).spawn(world)
    return world


# %% welding


def test_a_welded_body_follows_the_body_it_was_welded_to(box_beside_a_hand: World):
    """
    The box stays where it was welded to the hand, instead of falling.
    """
    world = box_beside_a_hand
    hand, box = world.get_body_by_name("hand"), world.get_body_by_name("box")
    simulation = MujocoSim(world=world, headless=True)
    simulation.start_stepped_simulation()
    try:
        simulation.step_simulation(timedelta(seconds=0.01))
        start = box.global_transform.to_np()

        simulation.weld(body=hand, held_body=box)
        simulation.step_simulation(timedelta(seconds=0.5))

        end = box.global_transform.to_np()
    finally:
        simulation.stop_simulation()

    # a weld is soft, so the weight of the box pulls it a few millimetres
    assert end[:3, 3].tolist() == pytest.approx(start[:3, 3].tolist(), abs=5e-3)
    assert end[:3, :3].flatten().tolist() == pytest.approx(
        start[:3, :3].flatten().tolist(), abs=1e-2
    )


def test_welding_a_body_the_simulation_lacks_is_refused(box_beside_a_hand: World):
    """
    A body the simulation was not built with cannot be welded.
    """
    world = box_beside_a_hand
    simulation = MujocoSim(world=world, headless=True)
    simulation.start_stepped_simulation()
    try:
        with pytest.raises(WeldFailedError):
            simulation.weld(
                body=world.get_body_by_name("hand"),
                held_body=Body(name=PrefixedName("elsewhere")),
            )
    finally:
        simulation.stop_simulation()


# %% releasing a weld


def test_a_released_body_falls_again(box_beside_a_hand: World):
    """
    Once the hand releases what is welded to it, the box falls below where it was held.
    """
    world = box_beside_a_hand
    hand, box = world.get_body_by_name("hand"), world.get_body_by_name("box")
    simulation = MujocoSim(world=world, headless=True)
    simulation.start_stepped_simulation()
    try:
        simulation.step_simulation(timedelta(seconds=0.01))
        simulation.weld(body=hand, held_body=box)
        simulation.step_simulation(timedelta(seconds=0.1))
        held_height = float(box.global_transform.to_np()[2, 3])

        simulation.release_welds(body=hand)
        simulation.step_simulation(timedelta(seconds=0.3))

        released_height = float(box.global_transform.to_np()[2, 3])
    finally:
        simulation.stop_simulation()

    # free fall drops it about 0.44 m in 0.3 s
    assert released_height < held_height - 0.2


def test_releasing_a_body_nothing_is_welded_to_keeps_the_simulation_as_it_is(
    box_beside_a_hand: World,
):
    """
    A hand holding nothing welded lets go of nothing, and the free box keeps falling.
    """
    world = box_beside_a_hand
    box = world.get_body_by_name("box")
    start_height = float(box.global_transform.to_np()[2, 3])
    simulation = MujocoSim(world=world, headless=True)
    simulation.start_stepped_simulation()
    try:
        simulation.release_welds(body=world.get_body_by_name("hand"))
        simulation.step_simulation(timedelta(seconds=0.3))
        end_height = float(box.global_transform.to_np()[2, 3])
    finally:
        simulation.stop_simulation()

    # free fall drops it about 0.44 m in 0.3 s
    assert end_height < start_height - 0.2


def test_releasing_the_welds_of_a_body_the_simulation_lacks_is_refused(
    box_beside_a_hand: World,
):
    """
    A body the simulation was not built with has no welds to release.
    """
    world = box_beside_a_hand
    simulation = MujocoSim(world=world, headless=True)
    simulation.start_stepped_simulation()
    try:
        with pytest.raises(WeldReleaseFailedError):
            simulation.release_welds(body=Body(name=PrefixedName("elsewhere")))
    finally:
        simulation.stop_simulation()
