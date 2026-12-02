"""
Tests of the shelf ontology demo in kinematic simulation: the choice of the shelf layer
and where the milk ends up.

Run it from the ``suturo_pick_and_place_challenge`` folder, with ROS 2 and the ROS
workspace sourced::

    python -m pytest perception/simulation/tests
"""

from __future__ import annotations

from dataclasses import dataclass

import pytest
from semantic_digital_twin.semantic_annotations.semantic_annotations import Food
from semantic_digital_twin.world import World

from perception.robot.shelf_ontology import BreakfastCereal, BreakfastFood
from perception.simulation import shelf_ontology_demo as demo

# %% running the demo


@dataclass(kw_only=True)
class SimulatedRun:
    """
    One run of the demo in kinematic simulation, the robot teleporting.
    """

    demonstration: demo.ShelfOntologyDemonstration
    """
    The demonstration that ran.
    """

    world: World
    """
    The world the demonstration ran in.
    """


@pytest.fixture(scope="module")
def simulated_run() -> SimulatedRun:
    """
    :return: The demo run once, as fast as it can, the robot teleporting.
    """
    demonstration = demo.ShelfOntologyDemonstration(
        real_time_factor=None, robot_teleports_instead_of_driving=True
    )
    return SimulatedRun(demonstration=demonstration, world=demonstration.run())


@pytest.fixture
def scene() -> SimulatedRun:
    """
    :return: The scene of the demo before the plan, built but not run.
    """
    demonstration = demo.ShelfOntologyDemonstration()
    world = demonstration.acquire_world()
    demonstration.tear_down()
    return SimulatedRun(demonstration=demonstration, world=world)


# %% choosing the shelf layer


def test_milk_is_put_next_to_the_cereal(scene: SimulatedRun) -> None:
    choice = scene.demonstration.choose_shelf(world=scene.world)
    cereal_layer_number = len(scene.demonstration.shelf_objects) - next(
        layer_index
        for layer_index, objects in enumerate(scene.demonstration.shelf_objects)
        if any(placement.annotation_type is BreakfastCereal for placement in objects)
    )
    assert (
        choice.shelf_number,
        choice.closest_neighbour.spoken_name,
        choice.shared_categories,
    ) == (cereal_layer_number, demo.SceneBody.CEREAL, [BreakfastFood, Food])


# %% where the milk ends up


def test_milk_ends_on_the_shelf_layer_with_the_cereal(
    simulated_run: SimulatedRun,
) -> None:
    world = simulated_run.world
    [cereal_layer] = [
        shelf_layer
        for shelf_layer in simulated_run.demonstration.shelf_layers(
            cupboard=simulated_run.demonstration.cupboard(world=world)
        )
        if any(
            neighbour.name.name == demo.SceneBody.CEREAL
            for neighbour in shelf_layer.objects
        )
    ]
    layer_box = cereal_layer.root.collision.as_bounding_box_collection_in_frame(
        world.root
    ).bounding_box()
    milk = world.get_kinematic_structure_entity_by_name(demo.SceneBody.MILK)
    milk_box = milk.collision.as_bounding_box_collection_in_frame(
        world.root
    ).bounding_box()
    milk_center = milk.global_pose.to_np()[:2, 3]
    assert (
        layer_box.min_x <= milk_center[0] <= layer_box.max_x,
        layer_box.min_y <= milk_center[1] <= layer_box.max_y,
        milk_box.min_z - layer_box.max_z,
    ) == (
        True,
        True,
        pytest.approx(simulated_run.demonstration.place_clearance, abs=1e-3),
    )
