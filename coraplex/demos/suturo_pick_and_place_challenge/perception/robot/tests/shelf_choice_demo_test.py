"""
Tests of the shelf choice demo: the categories, what it says about each shelf layer, the
choice of the shelf layer, and a run in kinematic simulation with RoboKudo and the
robot's voice mocked.

Run it from the ``suturo_pick_and_place_challenge`` folder, with ROS 2 and the ROS
workspace sourced::

    python -m pytest perception/robot/tests/shelf_choice_demo_test.py
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import pytest
from coraplex.perception import RoboKudoQuerying
from coraplex.plans.executors import KinematicallySimulatedPlanExecutor
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Apple,
    Cereal,
    Cup,
    DishwasherTab,
    Fork,
    Milk,
    Pringles,
    TomatoSoup,
)
from semantic_digital_twin.world import World
from ultralytics import YOLO

from perception.robot import shelf_choice_demo as demo
from perception.robot import table_demo
from perception.robokudo_pipeline.textured_objects import TexturedObject
from perception.robokudo_pipeline.yolo_weights import ModelFile
from perception.shelf_ontology import (
    DetectedObjectCategory,
    Drink,
    ObjectCategory,
    ShelfMatch,
    ShelfNeighbour,
)
from perception.surfaces import HorizontalRegion, LocatedObject, ShelfContents

from .table_demo_test import StandInMesh, designator_in_front

# %% the categories


@pytest.mark.parametrize(
    ("class_name", "object_category"),
    [
        (TexturedObject.MILK_MILSANI_PACK_LACTOSEFREE, ObjectCategory.DRINKS),
        (TexturedObject.SODA_FANTA_CAN_ZERO, ObjectCategory.DRINKS),
        ("soda_cocacocla_can_zero", ObjectCategory.DRINKS),
        (TexturedObject.MUESLI_VITALIS_BOX_NUTMIX, ObjectCategory.FOOD),
        (TexturedObject.TOMATOSOUP_CAMPBELLI_CAN, ObjectCategory.FOOD),
        (TexturedObject.MAYONNAISE_REMIA_BOTTLE, ObjectCategory.FOOD),
        (TexturedObject.CHIPS_STACKED_CAN_ORIGINAL, ObjectCategory.SNACKS),
        ("apple", ObjectCategory.PRODUCE),
        ("grapes", ObjectCategory.PRODUCE),
        ("cucumber", ObjectCategory.PRODUCE),
        ("cup_small", ObjectCategory.TABLEWARE),
        ("fork_dinner_redgrip", ObjectCategory.CUTLERY),
        ("pot_silver", ObjectCategory.COOKWARE),
        ("dishwashertab_somat_pack", ObjectCategory.CLEANING_SUPPLIES),
        ("sponge", ObjectCategory.CLEANING_SUPPLIES),
        ("rubikscube", ObjectCategory.TOYS),
        ("hammer_woodgrip", ObjectCategory.TOOLS),
        ("vase_curved_blackblue", ObjectCategory.DECORATIONS),
    ],
)
def test_detected_class_is_in_its_rulebook_category(
    class_name: str, object_category: ObjectCategory
) -> None:
    """
    Each detected class is in the category of the RoboCup@Home rulebook it is stored
    with.
    """
    assert (
        ObjectCategory.from_annotation_type(
            annotation_type=DetectedObjectCategory.categorize(class_name=class_name)
        )
        is object_category
    )


@pytest.mark.parametrize(
    ("annotation_type", "object_category"),
    [
        (Pringles, ObjectCategory.SNACKS),
        (TomatoSoup, ObjectCategory.FOOD),
        (DishwasherTab, ObjectCategory.CLEANING_SUPPLIES),
    ],
)
def test_shared_world_class_is_in_its_rulebook_category(
    annotation_type: type, object_category: ObjectCategory
) -> None:
    """
    A class of :mod:`semantic_digital_twin` that no class of the shelf ontology derives
    from is in the category of the RoboCup@Home rulebook it is stored with.
    """
    assert (
        ObjectCategory.from_annotation_type(annotation_type=annotation_type)
        is object_category
    )


def test_lemonade_is_a_drink_not_a_lemon() -> None:
    """
    Lemonade, whose class name begins like the lemon's, is a drink.
    """
    assert (
        DetectedObjectCategory.categorize(class_name="lemonade_vilsa_bottle_lime")
        is Drink
    )


@pytest.mark.parametrize(
    ("class_name", "shared_world_annotation_type"),
    [
        (TexturedObject.MILK_MILSANI_PACK_LACTOSEFREE, Milk),
        (TexturedObject.MUESLI_VITALIS_BOX_NUTMIX, Cereal),
        ("apple", Apple),
        ("cup_small", Cup),
        ("fork_dinner_redgrip", Fork),
        (TexturedObject.DISHWASHERTAB, DishwasherTab),
    ],
)
def test_shared_world_knows_the_most_specific_annotation_type(
    class_name: str, shared_world_annotation_type: type
) -> None:
    """
    An object goes into the shared world as the most specific class
    :mod:`semantic_digital_twin` defines for it.
    """
    assert (
        DetectedObjectCategory.categorize_in_semantic_digital_twin(
            class_name=class_name
        )
        is shared_world_annotation_type
    )


def test_unknown_class_has_no_category() -> None:
    """
    A class no member names is in no category.
    """
    assert (
        ObjectCategory.from_annotation_type(
            annotation_type=DetectedObjectCategory.categorize(class_name="spaceship")
        )
        is None
    )


@pytest.mark.skipif(
    not ModelFile.ULTIMATE_MODEL_V26.exists(),
    reason="The YOLO weights are missing from the models folder",
)
def test_every_class_the_weights_detect_has_a_category() -> None:
    """
    Every class the YOLO weights detect is in a category of the rulebook.
    """
    class_names = YOLO(str(ModelFile.ULTIMATE_MODEL_V26)).names.values()
    assert [
        class_name
        for class_name in class_names
        if ObjectCategory.from_annotation_type(
            annotation_type=DetectedObjectCategory.categorize(class_name=class_name)
        )
        is None
    ] == []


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


def test_milk_goes_to_the_drinks_not_to_the_cereal() -> None:
    """
    The milk goes onto the shelf layer with the Fanta, both drinks, not onto the lower
    one with the muesli.
    """
    choice = demo.ShelfChoiceDemonstration.choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[
                [TexturedObject.SODA_FANTA_CAN_ZERO],
                [TexturedObject.MUESLI_VITALIS_BOX_NUTMIX],
            ]
        ),
        stored_class_name=TexturedObject.MILK_MILSANI_PACK_LACTOSEFREE,
    )
    assert choice == ShelfMatch(
        shelf_number=1,
        same_category_neighbour=ShelfNeighbour(
            spoken_name=LocatedObject.to_spoken_name(
                class_name=TexturedObject.SODA_FANTA_CAN_ZERO
            ),
            category=Drink,
        ),
        shelf_is_empty=False,
    )


def test_muesli_goes_to_the_food_not_to_the_snacks() -> None:
    """
    The muesli goes onto the shelf layer with the tomato soup, both food, not onto the
    lower one with the chips, a snack.
    """
    choice = demo.ShelfChoiceDemonstration.choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[
                [TexturedObject.TOMATOSOUP_CAMPBELLI_CAN],
                [TexturedObject.CHIPS_STACKED_CAN_ORIGINAL],
                [TexturedObject.MILK_MILSANI_PACK_LACTOSEFREE],
            ]
        ),
        stored_class_name=TexturedObject.MUESLI_VITALIS_BOX_NUTMIX,
    )
    assert (choice.shelf_number, choice.same_category_neighbour.spoken_name) == (
        1,
        LocatedObject.to_spoken_name(
            class_name=TexturedObject.TOMATOSOUP_CAMPBELLI_CAN
        ),
    )


def test_apple_goes_to_the_grapes() -> None:
    """
    The apple goes onto the shelf layer with the grapes, both loose produce, not onto
    the lower one with the packed food.
    """
    choice = demo.ShelfChoiceDemonstration.choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[
                ["grapes"],
                [TexturedObject.TOMATOSOUP_CAMPBELLI_CAN],
            ]
        ),
        stored_class_name="apple",
    )
    assert choice.shelf_number == 1


def test_neighbour_of_the_same_category_is_found_among_others() -> None:
    """
    A shelf layer holding an object of the same category among others is chosen.
    """
    choice = demo.ShelfChoiceDemonstration.choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[
                ["cup_small", "soda_cocacocla_can_zero"],
                [],
            ]
        ),
        stored_class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
    )
    assert (choice.shelf_number, choice.same_category_neighbour.spoken_name) == (
        1,
        LocatedObject.to_spoken_name(class_name="soda_cocacocla_can_zero"),
    )


def test_of_unrelated_shelves_the_lower_preferred_one_is_chosen() -> None:
    """
    If no shelf layer holds an object of the same category, the lower of the preferred
    shelf layers is chosen.
    """
    choice = demo.ShelfChoiceDemonstration.choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[["cup_small"], ["rubikscube"], ["pot_silver"], []]
        ),
        stored_class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
    )
    assert (choice.shelf_number, choice.same_category_neighbour) == (3, None)


def test_of_unrelated_preferred_shelves_an_empty_one_is_chosen() -> None:
    """
    If no shelf layer holds an object of the same category, an empty preferred shelf
    layer is chosen before a lower preferred one holding only objects of other
    categories.
    """
    choice = demo.ShelfChoiceDemonstration.choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[["cup_small"], [], ["rubikscube"], ["pot_silver"]]
        ),
        stored_class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
    )
    assert choice == ShelfMatch(
        shelf_number=2, same_category_neighbour=None, shelf_is_empty=True
    )


def test_same_category_on_a_preferred_shelf_is_chosen_first() -> None:
    """
    Of the shelf layers holding an object of the same category, a preferred one is
    chosen before the lowest.
    """
    choice = demo.ShelfChoiceDemonstration.choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[
                [],
                ["soda_cocacocla_can_zero"],
                [],
                ["water_jumbo_bottle"],
            ]
        ),
        stored_class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
    )
    assert choice.shelf_number == 2


def test_same_category_wins_over_a_preferred_shelf() -> None:
    """
    A shelf layer holding an object of the same category is chosen even if it is not
    a preferred one.
    """
    choice = demo.ShelfChoiceDemonstration.choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[[], [], [], ["soda_cocacocla_can_zero"]]
        ),
        stored_class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
    )
    assert choice.shelf_number == 4


def test_object_without_a_category_is_put_apart() -> None:
    """
    An object in no category goes onto an empty shelf layer, even beside objects that
    are in no category either.
    """
    choice = demo.ShelfChoiceDemonstration.choose_shelf(
        all_shelf_contents=build_shelf_contents(
            class_names_per_shelf=[[], ["spaceship"], [], []]
        ),
        stored_class_name="spaceship",
    )
    assert choice == ShelfMatch(
        shelf_number=3, same_category_neighbour=None, shelf_is_empty=True
    )


def test_choice_of_an_empty_shelf_says_it_is_empty() -> None:
    """
    The choice of an empty shelf layer says that it is empty.
    """
    choice = ShelfMatch(
        shelf_number=3, same_category_neighbour=None, shelf_is_empty=True
    )
    assert choice.explain_choice(stored_spoken_name="soda fanta can zero") == (
        "I will put the soda fanta can zero on shelf 3, which is empty, "
        "since nothing on the shelves is in its category."
    )


def test_choice_is_explained_by_the_shared_category() -> None:
    """
    The choice is explained by the category the object shares with its neighbour, as
    the rulebook names it.
    """
    choice = ShelfMatch(
        shelf_number=2,
        same_category_neighbour=ShelfNeighbour(
            spoken_name="soda fanta can zero", category=Drink
        ),
        shelf_is_empty=False,
    )
    assert choice.explain_choice(
        stored_spoken_name="milk milsani pack lactosefree"
    ) == (
        "I will put the milk milsani pack lactosefree on shelf 2, next to the soda "
        f"fanta can zero, because both are {ObjectCategory.DRINKS.value.spoken_name}."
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
