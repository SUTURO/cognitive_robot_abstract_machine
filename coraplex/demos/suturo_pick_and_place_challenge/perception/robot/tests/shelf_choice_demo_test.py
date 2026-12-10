"""
Tests of the shelf choice demo: the categories, what it says about each shelf layer, the
choice of the shelf layer, and a run in kinematic simulation with RoboKudo and the
robot's voice mocked.

Run it from the ``robot`` folder, with ROS 2 and the ROS workspace sourced::

    python -m pytest tests/shelf_choice_demo_test.py
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import pytest
from coraplex.perception import RoboKudoQuerying
from coraplex.plans.executors import KinematicallySimulatedPlanExecutor
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import Food
from semantic_digital_twin.world import World

import shelf_choice_demo as demo
import table_demo
from perception_m1_robokudo.textured_objects import TexturedObject
from shelf_ontology import (
    BreakfastCereal,
    BreakfastFood,
    BreakfastMilk,
    DetectedObjectCategory,
    Drink,
    ShelfMatch,
    ShelfNeighbour,
    SolidFood,
)
from surfaces import HorizontalRegion, LocatedObject, ShelfContents

from .table_demo_test import StandInMesh, designator_in_front

# %% the categories


def test_muesli_is_breakfast_cereal() -> None:
    """
    Muesli is categorized as breakfast cereal by its class name.
    """
    assert (
        DetectedObjectCategory.categorize(
            class_name=TexturedObject.MUESLI_VITALIS_BOX_NUTMIX
        )
        is BreakfastCereal
    )


def test_unknown_class_is_only_graspable() -> None:
    """
    A class no category names is only graspable.
    """
    assert DetectedObjectCategory.categorize(class_name="rubikscube") is (IsGraspable)


# %% what is said about a shelf layer


def test_shelf_objects_are_named_with_where_they_stand() -> None:
    """
    Each object on a shelf layer is named with the third it stands in.
    """
    shelf_contents = ShelfContents(
        shelf_number=2,
        objects=[
            LocatedObject(class_name="milk_ja_pack", region=HorizontalRegion.LEFT),
            LocatedObject(class_name="apple", region=HorizontalRegion.RIGHT),
        ],
    )
    assert shelf_contents.describe(objects_said=2) == (
        f"Shelf 2 has a milk ja pack {HorizontalRegion.LEFT} "
        f"and an apple {HorizontalRegion.RIGHT}."
    )


def test_objects_beyond_those_said_are_only_counted() -> None:
    """
    Objects beyond the ones named are only counted.
    """
    shelf_contents = ShelfContents(
        shelf_number=1,
        objects=[
            LocatedObject(class_name="milk_ja_pack", region=HorizontalRegion.LEFT),
            LocatedObject(class_name="apple", region=HorizontalRegion.MIDDLE),
            LocatedObject(class_name="cup_small", region=HorizontalRegion.RIGHT),
        ],
    )
    assert shelf_contents.describe(objects_said=1) == (
        f"Shelf 1 has a milk ja pack {HorizontalRegion.LEFT} and 2 more objects."
    )


def test_empty_shelf_is_said_to_be_empty() -> None:
    """
    A shelf layer without objects is said to be empty.
    """
    assert (
        ShelfContents(shelf_number=1, objects=[]).describe(objects_said=3)
        == "Shelf 1 is empty."
    )


# %% choosing the shelf layer


def build_shelf_contents(
    *, class_names_per_shelf: list[list[str]]
) -> list[ShelfContents]:
    """
    :param class_names_per_shelf: The classes of the objects on each shelf layer, from
        the top down.
    :return: The contents of the shelf layers, every object in the middle.
    """
    return [
        ShelfContents(
            shelf_number=shelf_number,
            objects=[
                LocatedObject(class_name=class_name, region=HorizontalRegion.MIDDLE)
                for class_name in class_names
            ],
        )
        for shelf_number, class_names in enumerate(class_names_per_shelf, start=1)
    ]


def test_shelf_with_breakfast_food_is_chosen_for_the_muesli() -> None:
    """
    The muesli goes onto the shelf layer with the milk, both breakfast food.
    """
    choice = demo.ShelfChoiceDemonstration.choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[
                ["soda_fanta_can_zero"],
                ["milk_ja_pack", "cup_small"],
            ]
        ),
        stored_class_name=TexturedObject.MUESLI_VITALIS_BOX_NUTMIX,
    )
    assert choice == ShelfMatch(
        shelf_number=2,
        closest_neighbour=ShelfNeighbour(
            spoken_name="milk ja pack", category=BreakfastMilk
        ),
        shared_categories=[BreakfastFood, Food],
        shelf_is_empty=False,
    )


def test_shelf_with_a_drink_is_chosen_for_the_fanta() -> None:
    """
    The Fanta goes onto the shelf layer with the cola, both drinks.
    """
    choice = demo.ShelfChoiceDemonstration.choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[
                ["cereal_jumbo_box_special"],
                ["soda_jumbo_bottle_cola"],
                [],
                [],
            ]
        ),
        stored_class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
    )
    assert choice == ShelfMatch(
        shelf_number=2,
        closest_neighbour=ShelfNeighbour(
            spoken_name="soda jumbo bottle cola", category=Drink
        ),
        shared_categories=[Drink, Food],
        shelf_is_empty=False,
    )


def test_shelf_with_solid_food_is_chosen_for_the_mayonnaise() -> None:
    """
    The mayonnaise goes onto the shelf layer with the cereal, both solid food, not onto
    the lower one with the cola, a drink.
    """
    choice = demo.ShelfChoiceDemonstration.choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[
                ["cereal_jumbo_box_special"],
                ["soda_jumbo_bottle_cola"],
                [],
                [],
            ]
        ),
        stored_class_name=TexturedObject.MAYONNAISE_REMIA_BOTTLE,
    )
    assert choice == ShelfMatch(
        shelf_number=1,
        closest_neighbour=ShelfNeighbour(
            spoken_name="cereal jumbo box special", category=BreakfastCereal
        ),
        shared_categories=[SolidFood, Food],
        shelf_is_empty=False,
    )


def test_of_unrelated_shelves_the_lowest_is_chosen() -> None:
    """
    If no shelf layer holds a related object, the lowest is chosen.
    """
    choice = demo.ShelfChoiceDemonstration.choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[["cup_small"], ["rubikscube"]]
        ),
        stored_class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
    )
    assert (choice.shelf_number, choice.closest_neighbour) == (2, None)


def test_of_unrelated_shelves_an_empty_one_is_chosen() -> None:
    """
    If no shelf layer holds a related object, an empty one is chosen before a lower one
    holding only unrelated objects.
    """
    choice = demo.ShelfChoiceDemonstration.choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[[], ["rubikscube"]]
        ),
        stored_class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
    )
    assert choice == ShelfMatch(
        shelf_number=1,
        closest_neighbour=None,
        shared_categories=[],
        shelf_is_empty=True,
    )


def test_choice_of_an_empty_shelf_says_it_is_empty() -> None:
    """
    The choice of an empty shelf layer says that it is empty.
    """
    choice = ShelfMatch(
        shelf_number=3,
        closest_neighbour=None,
        shared_categories=[],
        shelf_is_empty=True,
    )
    assert choice.explain_choice(stored_spoken_name="soda fanta can zero") == (
        "I would put the soda fanta can zero on shelf 3, which is empty, "
        "since nothing on the shelves is related to it."
    )


def test_choice_is_explained_by_the_most_specific_shared_category() -> None:
    """
    The choice is explained by the most specific category shared with the neighbour.
    """
    choice = ShelfMatch(
        shelf_number=2,
        closest_neighbour=ShelfNeighbour(
            spoken_name="milk ja pack", category=BreakfastMilk
        ),
        shared_categories=[BreakfastFood, Food],
        shelf_is_empty=False,
    )
    assert choice.explain_choice(stored_spoken_name="muesli vitalis box nutmix") == (
        "I would put the muesli vitalis box nutmix on shelf 2, "
        "because it shares the category breakfast food with the milk ja pack there."
    )


def test_object_stands_on_the_shelf_layer_below_it() -> None:
    """
    An object stands on the highest shelf layer below its center.
    """
    demonstration = demo.ShelfChoiceDemonstration()
    lowest, *_, highest = sorted(surface.height for surface in demonstration.surfaces)
    assert [
        demonstration.supporting_surface_height(height=height)
        for height in (lowest - 0.05, lowest + 0.05, highest + 0.05)
    ] == [None, lowest, highest]


# %% running the demo


@dataclass(kw_only=True)
class SimulatedRun:
    """
    One run of the demo in kinematic simulation, with RoboKudo and the robot's voice
    mocked.
    """

    demonstration: demo.ShelfChoiceDemonstration
    """
    The demonstration that ran.
    """

    world: World
    """
    The world the demonstration ran in.
    """

    hsrb: HSRB
    """
    The robot that ran the demo.
    """

    world_T_robot_before_the_run: np.ndarray
    """
    Where the robot stood in the world before the demo ran.
    """

    sentences: list[str] = field(default_factory=list)
    """
    What the robot said, in order.
    """

    settling_waits: list[float] = field(default_factory=list)
    """
    How long the robot waited before each question to RoboKudo, in seconds, in order.
    """


@pytest.fixture(scope="module")
def simulated_run() -> SimulatedRun:
    """
    :return: The demo run once in kinematic simulation, RoboKudo answering every look
        with a soda on the left of the highest shelf layer and milk in the middle of
        the lowest.
    """
    demonstration = demo.ShelfChoiceDemonstration(
        executor_type=KinematicallySimulatedPlanExecutor
    )
    lowest, *_, highest = sorted(surface.height for surface in demonstration.surfaces)
    world = demonstration.acquire_world()
    [hsrb] = world.get_semantic_annotations_by_type(HSRB)
    run = SimulatedRun(
        demonstration=demonstration,
        world=world,
        hsrb=hsrb,
        world_T_robot_before_the_run=world.compute_forward_kinematics_np(
            world.root, hsrb.root
        ),
    )
    seen_objects = [
        designator_in_front(
            object_type=object_type,
            frame_id=hsrb.root.name.name,
            distance=demonstration.look_target_distance,
            leftward_offset=leftward_offset,
            height=shelf_height + demonstration.look_height_above_surface,
        )
        for object_type, leftward_offset, shelf_height in (
            ("soda_fanta_can_zero", demonstration.surface_width / 3, highest),
            ("milk_ja_pack", 0.0, lowest),
        )
    ]
    with pytest.MonkeyPatch.context() as monkeypatch:
        monkeypatch.setattr(TexturedObject, "mesh_file", StandInMesh.SODA)
        monkeypatch.setattr(
            RoboKudoQuerying, "ask", lambda querying, requested: seen_objects
        )
        monkeypatch.setattr(
            demo.ShelfChoiceDemonstration,
            "say",
            lambda demonstration_saying, sentence: run.sentences.append(sentence),
        )
        monkeypatch.setattr(table_demo, "sleep", run.settling_waits.append)
        demonstration.perform_plan(world)
    demonstration.tear_down()
    return run


def test_robot_says_each_shelf_from_the_top_then_its_choice(
    simulated_run: SimulatedRun,
) -> None:
    """
    The robot says what stands on each shelf layer from the top down, then its choice
    for each object to put away.
    """
    demonstration = simulated_run.demonstration
    shelf_count = len(demonstration.surfaces)
    all_shelf_contents = [
        ShelfContents(
            shelf_number=1,
            objects=[
                LocatedObject(
                    class_name="soda_fanta_can_zero", region=HorizontalRegion.LEFT
                )
            ],
        ),
        *[
            ShelfContents(shelf_number=shelf_number, objects=[])
            for shelf_number in range(2, shelf_count)
        ],
        ShelfContents(
            shelf_number=shelf_count,
            objects=[
                LocatedObject(class_name="milk_ja_pack", region=HorizontalRegion.MIDDLE)
            ],
        ),
    ]
    assert simulated_run.sentences == [
        *[shelf_contents.describe() for shelf_contents in all_shelf_contents],
        " ".join(
            demonstration.choose_shelf(
                all_shelf_contents=all_shelf_contents,
                stored_class_name=stored_class_name,
            ).explain_choice(
                stored_spoken_name=LocatedObject.to_spoken_name(
                    class_name=stored_class_name
                )
            )
            for stored_class_name in demonstration.stored_class_names
        ),
    ]


def test_robot_waits_for_the_camera_before_each_question(
    simulated_run: SimulatedRun,
) -> None:
    """
    Before it asks RoboKudo about a shelf layer, the robot waits for its camera to
    settle.
    """
    demonstration = simulated_run.demonstration
    assert simulated_run.settling_waits == [demonstration.camera_settling_time] * len(
        demonstration.surfaces
    )


def test_base_is_held_while_the_robot_moves_its_arm_and_head(
    simulated_run: SimulatedRun,
) -> None:
    """
    The robot does not drive: its base stands still whenever it moves its arm or head.
    """
    assert simulated_run.hsrb.mobile_base.full_body_controlled is False


def test_robot_stands_where_it_started(simulated_run: SimulatedRun) -> None:
    """
    After looking at every shelf layer, the robot stands where it started.
    """
    world = simulated_run.world
    assert np.allclose(
        world.compute_forward_kinematics_np(world.root, simulated_run.hsrb.root),
        simulated_run.world_T_robot_before_the_run,
        atol=1e-3,
    )
