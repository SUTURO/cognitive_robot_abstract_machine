"""
Tests of the shelf choice RViz demo in kinematic simulation: the choice of the shelf
layer and where the milk ends up, next to the other drinks.

Run it from the ``suturo_pick_and_place_challenge`` folder, with ROS 2 and the ROS
workspace sourced::

    python -m pytest perception/simulation/tests
"""

from __future__ import annotations

from dataclasses import dataclass, field

import pytest
from semantic_digital_twin.world import World

from perception.robot.shelf_ontology import Soda
from perception.robot.surfaces import HorizontalRegion, LocatedObject, ShelfContents
from perception.simulation import shelf_choice_rviz_demo as demo

# %% running the demo


@dataclass(kw_only=True)
class SimulatedRun:
    """
    One run of the demo in kinematic simulation, the robot teleporting.
    """

    demonstration: demo.ShelfChoiceRvizDemonstration
    """
    The demonstration that ran.
    """

    world: World
    """
    The world the demonstration ran in.
    """

    sentences: list[str] = field(default_factory=list)
    """
    What the robot said, in order.
    """


@pytest.fixture(scope="module")
def simulated_run() -> SimulatedRun:
    """
    :return: The demo run once, as fast as it can, the robot teleporting.
    """
    demonstration = demo.ShelfChoiceRvizDemonstration(
        real_time_factor=None, robot_teleports_instead_of_driving=True
    )
    sentences = []
    with pytest.MonkeyPatch.context() as monkeypatch:
        monkeypatch.setattr(
            demo.ShelfChoiceRvizDemonstration,
            "say",
            lambda demonstration_saying, sentence: sentences.append(sentence),
        )
        world = demonstration.run()
    return SimulatedRun(demonstration=demonstration, world=world, sentences=sentences)


@pytest.fixture
def scene() -> SimulatedRun:
    """
    :return: The scene of the demo before the plan, built but not run.
    """
    demonstration = demo.ShelfChoiceRvizDemonstration()
    world = demonstration.acquire_world()
    demonstration.tear_down()
    return SimulatedRun(demonstration=demonstration, world=world)


# %% choosing the shelf layer


def test_milk_is_put_next_to_the_soda(scene: SimulatedRun) -> None:
    """
    The milk is chosen to go onto the shelf layer with the soda, both drinks, rather
    than next to the cereal.
    """
    choice = scene.demonstration.choose_shelf(world=scene.world)
    soda_layer_number = len(scene.demonstration.shelf_objects) - next(
        layer_index
        for layer_index, objects in enumerate(scene.demonstration.shelf_objects)
        if any(placement.annotation_type is Soda for placement in objects)
    )
    assert (choice.shelf_number, choice.same_category_neighbour.spoken_name) == (
        soda_layer_number,
        demo.SceneBody.SODA,
    )


# %% where the milk ends up


def test_milk_ends_on_the_shelf_layer_with_the_soda(
    simulated_run: SimulatedRun,
) -> None:
    """
    The milk ends standing on the shelf layer with the soda.
    """
    world = simulated_run.world
    [soda_layer] = [
        shelf_layer
        for shelf_layer in simulated_run.demonstration.shelf_layers(
            cupboard=simulated_run.demonstration.cupboard(world=world)
        )
        if any(
            neighbour.name.name == demo.SceneBody.SODA
            for neighbour in shelf_layer.objects
        )
    ]
    layer_box = soda_layer.root.collision.as_bounding_box_collection_in_frame(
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


# %% what the robot says


def test_robot_says_each_shelf_from_the_top_then_its_choice(
    simulated_run: SimulatedRun,
) -> None:
    """
    The robot says what stands on each shelf layer from the top down, then its choice.
    """
    demonstration = simulated_run.demonstration
    shelf_sentences = [
        ShelfContents(shelf_number=shelf_number, objects=objects).describe()
        for shelf_number, objects in enumerate(
            [
                [
                    LocatedObject(
                        class_name=demo.SceneBody.CEREAL, region=HorizontalRegion.LEFT
                    )
                ],
                [
                    LocatedObject(
                        class_name=demo.SceneBody.SODA, region=HorizontalRegion.LEFT
                    )
                ],
                [
                    LocatedObject(
                        class_name=demo.SceneBody.CUP, region=HorizontalRegion.LEFT
                    ),
                    LocatedObject(
                        class_name=demo.SceneBody.BOWL, region=HorizontalRegion.RIGHT
                    ),
                ],
                [],
            ],
            start=1,
        )
    ]
    assert simulated_run.sentences == [
        *shelf_sentences,
        demonstration.choose_shelf(world=simulated_run.world).explain_choice(
            stored_spoken_name=demo.SceneBody.MILK
        ),
    ]
