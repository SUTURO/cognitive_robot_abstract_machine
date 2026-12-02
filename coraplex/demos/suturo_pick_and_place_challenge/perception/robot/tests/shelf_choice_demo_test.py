"""Tests of the shelf choice demo: the categories, what it says about each shelf layer,
the choice of the shelf layer, and a run in kinematic simulation with RoboKudo and the
robot's voice mocked.

Run it from the ``robot`` folder, with ROS 2 and the ROS workspace sourced::

    python -m pytest tests/shelf_choice_demo_test.py
"""

from __future__ import annotations

from dataclasses import dataclass, field

import pytest
from coraplex.perception import RoboKudoQuerying
from coraplex.plans.executors import KinematicallySimulatedPlanExecutor
from geometry_msgs.msg import Point, PoseStamped
from geometry_msgs.msg import Pose as PoseMessage
from robokudo_msgs.msg import ObjectDesignator
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import Food
from std_msgs.msg import Header

import shelf_choice_demo as demo
from perception_m1_robokudo.annotators.located_objects_announcer import (
    HorizontalRegion,
    LocatedObject,
)
from perception_m1_robokudo.textured_objects import TexturedObject
from shelf_ontology import (
    BreakfastCereal,
    BreakfastFood,
    BreakfastMilk,
    ShelfMatch,
    ShelfNeighbour,
)

# %% the categories


def test_muesli_is_breakfast_cereal() -> None:
    assert (
        demo.DetectedObjectCategory.categorize(
            class_name=TexturedObject.MUESLI_VITALIS_BOX_NUTMIX
        )
        is BreakfastCereal
    )


def test_unknown_class_is_only_graspable() -> None:
    assert demo.DetectedObjectCategory.categorize(class_name="rubikscube") is (
        IsGraspable
    )


# %% what is said about a shelf layer


def test_shelf_objects_are_named_with_where_they_stand() -> None:
    shelf_contents = demo.ShelfContents(
        shelf_number=2,
        objects=[
            LocatedObject(class_name="milk_ja_pack", region=HorizontalRegion.LEFT),
            LocatedObject(class_name="apple", region=HorizontalRegion.RIGHT),
        ],
    )
    assert shelf_contents.describe(objects_said=2) == (
        f"Shelf 2 from the top has a milk ja pack {HorizontalRegion.LEFT} "
        f"and an apple {HorizontalRegion.RIGHT}."
    )


def test_objects_beyond_those_said_are_only_counted() -> None:
    shelf_contents = demo.ShelfContents(
        shelf_number=1,
        objects=[
            LocatedObject(class_name="milk_ja_pack", region=HorizontalRegion.LEFT),
            LocatedObject(class_name="apple", region=HorizontalRegion.MIDDLE),
            LocatedObject(class_name="cup_small", region=HorizontalRegion.RIGHT),
        ],
    )
    assert shelf_contents.describe(objects_said=1) == (
        f"Shelf 1 from the top has a milk ja pack {HorizontalRegion.LEFT} "
        f"and 2 more objects."
    )


def test_empty_shelf_is_said_to_be_empty() -> None:
    assert (
        demo.ShelfContents(shelf_number=1, objects=[]).describe(objects_said=3)
        == "Shelf 1 from the top is empty."
    )


# %% choosing the shelf layer


def build_shelf_contents(
    *, class_names_per_shelf: list[list[str]]
) -> list[demo.ShelfContents]:
    """
    :param class_names_per_shelf: The classes of the objects on each shelf layer, from
        the top down.
    :return: The contents of the shelf layers, every object in the middle.
    """
    return [
        demo.ShelfContents(
            shelf_number=shelf_number,
            objects=[
                LocatedObject(class_name=class_name, region=HorizontalRegion.MIDDLE)
                for class_name in class_names
            ],
        )
        for shelf_number, class_names in enumerate(class_names_per_shelf, start=1)
    ]


def test_shelf_with_breakfast_food_is_chosen_for_the_muesli() -> None:
    choice = demo.ShelfChoiceDemonstration().choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[
                ["soda_fanta_can_zero"],
                ["milk_ja_pack", "cup_small"],
            ]
        )
    )
    assert choice == ShelfMatch(
        shelf_number=2,
        closest_neighbour=ShelfNeighbour(
            spoken_name="milk ja pack", category=BreakfastMilk
        ),
        shared_categories=[BreakfastFood, Food],
    )


def test_of_unrelated_shelves_the_lowest_is_chosen() -> None:
    choice = demo.ShelfChoiceDemonstration().choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[["cup_small"], ["rubikscube"]]
        )
    )
    assert (choice.shelf_number, choice.closest_neighbour) == (2, None)


def test_choice_is_explained_by_the_most_specific_shared_category() -> None:
    choice = ShelfMatch(
        shelf_number=2,
        closest_neighbour=ShelfNeighbour(
            spoken_name="milk ja pack", category=BreakfastMilk
        ),
        shared_categories=[BreakfastFood, Food],
    )
    assert choice.explain_choice(stored_spoken_name="muesli vitalis box nutmix") == (
        "I would put the muesli vitalis box nutmix on shelf 2 from the top, "
        "because like the milk ja pack there, it is breakfast food."
    )


def test_object_stands_on_the_shelf_layer_below_it() -> None:
    demonstration = demo.ShelfChoiceDemonstration()
    lowest, *_, highest = [
        shelf_layer.height for shelf_layer in demonstration.shelf_layers
    ]
    assert [
        demonstration.supporting_shelf_height(height=height)
        for height in (lowest - 0.05, lowest + 0.05, highest + 0.05)
    ] == [None, lowest, highest]


# %% running the demo


@dataclass(kw_only=True)
class SimulatedRun:
    """One run of the demo in kinematic simulation, with RoboKudo and the
    robot's voice mocked."""

    demonstration: demo.ShelfChoiceDemonstration
    """The demonstration that ran."""

    sentences: list[str] = field(default_factory=list)
    """What the robot said, in order."""


def designator_on_shelf(
    *,
    object_type: str,
    frame_id: str,
    distance: float,
    leftward_offset: float,
    height: float,
) -> ObjectDesignator:
    """
    :param object_type: The class RoboKudo answers the object with.
    :param frame_id: The frame of the robot's base.
    :param distance: How far in front of the robot's base the object stands.
    :param leftward_offset: How far left of the robot's base the object stands.
    :param height: How high above the floor the object's center is.
    :return: The designator RoboKudo answers the object with.
    """
    return ObjectDesignator(
        type=object_type,
        pose=[
            PoseStamped(
                header=Header(frame_id=frame_id),
                pose=PoseMessage(
                    position=Point(x=distance, y=leftward_offset, z=height)
                ),
            )
        ],
    )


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
    run = SimulatedRun(demonstration=demonstration)
    lowest, *_, highest = [
        shelf_layer.height for shelf_layer in demonstration.shelf_layers
    ]
    world = demonstration.acquire_world()
    [hsrb] = world.get_semantic_annotations_by_type(HSRB)
    seen_objects = [
        designator_on_shelf(
            object_type=object_type,
            frame_id=hsrb.root.name.name,
            distance=demonstration.look_target_distance,
            leftward_offset=leftward_offset,
            height=shelf_height + demonstration.look_height_above_shelf,
        )
        for object_type, leftward_offset, shelf_height in (
            ("soda_fanta_can_zero", demonstration.shelf_width / 3, highest),
            ("milk_ja_pack", 0.0, lowest),
        )
    ]
    with pytest.MonkeyPatch.context() as monkeypatch:
        monkeypatch.setattr(
            RoboKudoQuerying, "ask", lambda querying, requested: seen_objects
        )
        monkeypatch.setattr(
            demo.ShelfChoiceDemonstration,
            "say",
            lambda demonstration_saying, sentence: run.sentences.append(sentence),
        )
        demonstration.perform_plan(world)
    demonstration.tear_down()
    return run


def test_robot_says_each_shelf_from_the_top_then_its_choice(
    simulated_run: SimulatedRun,
) -> None:
    demonstration = simulated_run.demonstration
    shelf_count = len(demonstration.shelf_layers)
    all_shelf_contents = [
        demo.ShelfContents(
            shelf_number=1,
            objects=[
                LocatedObject(
                    class_name="soda_fanta_can_zero", region=HorizontalRegion.LEFT
                )
            ],
        ),
        *[
            demo.ShelfContents(shelf_number=shelf_number, objects=[])
            for shelf_number in range(2, shelf_count)
        ],
        demo.ShelfContents(
            shelf_number=shelf_count,
            objects=[
                LocatedObject(class_name="milk_ja_pack", region=HorizontalRegion.MIDDLE)
            ],
        ),
    ]
    assert simulated_run.sentences == [
        *[
            shelf_contents.describe(objects_said=demonstration.objects_said_per_shelf)
            for shelf_contents in all_shelf_contents
        ],
        demonstration.choose_shelf(
            all_shelf_contents=all_shelf_contents
        ).explain_choice(
            stored_spoken_name=demonstration.stored_class_name.replace("_", " ")
        ),
    ]
