"""
Finding what the names in a plan stand for.
"""

from __future__ import annotations

import pytest
from cramspeech.execution.named_world import NamedWorld
from cramspeech.planning_core.plan_language import ObjectSuperlative
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Door,
    Drawer,
    Fridge,
    Milk,
    Pringles,
)
from semantic_digital_twin.world import World


# %% names
def test_furniture_is_named_after_its_body(home: World) -> None:
    """
    A person who says coffee table does not mean just any table.
    """
    named_world = NamedWorld(world=home)

    coffee_table = home.get_semantic_annotation_by_name(name="coffee_table")
    assert named_world.locations["coffee_table_1"] is coffee_table
    assert named_world.get_label(entity=coffee_table) == "coffee table"
    assert {"coffee_table_1", "coffee table", "table", "furniture"}.issubset(
        named_world.get_names(entity=coffee_table)
    )


def test_location_identifiers_match_named_entities(home: World) -> None:
    """
    Every room, floor and piece of furniture resolves through
    :attr:`NamedWorld.locations`.
    """
    named_world = NamedWorld(world=home)

    identifiers = {
        named_world.get_identifier(entity=entity)
        for entity in (
            *named_world.rooms,
            *(room.floor for room in named_world.rooms),
            *named_world.furniture,
        )
    }
    assert identifiers == set(named_world.locations)


def test_floor_stands_for_its_room(home: World) -> None:
    """
    The robot cannot tell an object on the floor from one in the room.
    """
    named_world = NamedWorld(world=home)

    assert named_world.locations["floor_1"] is named_world.locations["kitchen_1"]
    assert named_world.get_room(identifier="coffee_table_1") is named_world.get_room(
        identifier="living_room_1"
    )


# %% objects
@pytest.mark.parametrize(
    ("words", "location", "superlative", "expected_names"),
    [
        ("cereals", "desk_1", ObjectSuperlative.BIGGEST, ["big_cereal", "cereal"]),
        (
            "cereal",
            "living_room_1",
            ObjectSuperlative.SMALLEST,
            ["cereal", "big_cereal"],
        ),
        ("Cereal", "desk_1", ObjectSuperlative.THINNEST, ["cereal", "big_cereal"]),
        ("fruit", "refrigerator_1", None, ["apple"]),
        ("milk", "desk_1", None, []),
    ],
)
def test_objects_are_found_by_their_words_at_a_location(
    home: World,
    words: str,
    location: str,
    superlative: ObjectSuperlative | None,
    expected_names: list[str],
) -> None:
    """
    The words may be in the plural or name a more general type.
    """
    objects = NamedWorld(world=home).find_objects(
        words=words, location_identifier=location, superlative=superlative
    )

    assert [item.name.name for item in objects] == expected_names


@pytest.mark.parametrize("words", ["pringles", "Pringles"])
def test_name_that_looks_like_a_plural_is_found(home_copy: World, words: str) -> None:
    """
    There is no such thing as a pringle.
    """
    [milk] = home_copy.get_semantic_annotations_by_type(semantic_annotation_type=Milk)
    with home_copy.modify_world():
        pringles = Pringles(root=milk.root)
        home_copy.remove_semantic_annotation(semantic_annotation=milk)
        home_copy.add_semantic_annotation(semantic_annotation=pringles)

    objects = NamedWorld(world=home_copy).find_objects(
        words=words, location_identifier="kitchen_1"
    )

    assert objects == [pringles]


# %% surfaces
@pytest.mark.parametrize(
    ("identifier", "expected_names"),
    [
        ("coffee_table_1", {"coffee_table"}),
        ("kitchen_island_1", {"sideboard"}),
        ("cupboard_1", {"cupboard_shelf_0", "cupboard_shelf_1"}),
        ("refrigerator_1", set()),
        ("sink_1", set()),
        ("kitchen_1", {"counter_top", "sideboard"}),
    ],
)
def test_things_stand_on_boards_counter_tops_and_furniture(
    home: World, identifier: str, expected_names: set[str]
) -> None:
    """
    In a room only what is in plain sight counts, not the inside of a cabinet.
    """
    surfaces = NamedWorld(world=home).find_surfaces(identifier=identifier)

    assert {surface.name.name for surface in surfaces} == expected_names


@pytest.mark.parametrize("board_name", ["cupboard_shelf_0", "cupboard_shelf_1"])
def test_object_stands_on_the_board_below_it(home_copy: World, board_name: str) -> None:
    """
    The cupboard has two boards, and the milk stands on one of them.
    """
    [milk] = home_copy.get_semantic_annotations_by_type(semantic_annotation_type=Milk)
    board = home_copy.get_semantic_annotation_by_name(name=board_name)
    pose = board.root.global_pose
    milk.root.parent_connection.origin = (
        HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=pose.x, y=pose.y, z=pose.z + 0.12, reference_frame=home_copy.root
        )
    )

    surface = NamedWorld(world=home_copy).find_surface_under(item=milk)

    assert surface is board


def test_object_on_a_part_of_a_table_stands_on_the_table(home_copy: World) -> None:
    """
    The cooktop is a body of its own that is let into the table.
    """
    [milk] = home_copy.get_semantic_annotations_by_type(semantic_annotation_type=Milk)
    cooktop_pose = home_copy.get_body_by_name(name="cooktop").global_pose
    milk.root.parent_connection.origin = (
        HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=cooktop_pose.x,
            y=cooktop_pose.y,
            z=cooktop_pose.z + 0.2,
            reference_frame=home_copy.root,
        )
    )

    surface = NamedWorld(world=home_copy).find_surface_under(item=milk)

    assert surface is home_copy.get_semantic_annotation_by_name(name="cooking_table")


def test_object_on_top_of_a_cupboard_stands_on_the_cupboard(home_copy: World) -> None:
    """
    The boards of the cupboard are below the milk too, but inside.
    """
    [milk] = home_copy.get_semantic_annotations_by_type(semantic_annotation_type=Milk)
    named_world = NamedWorld(world=home_copy)
    cupboard = named_world.locations["cupboard_1"]
    box = cupboard.bounding_box_collection_in_frame(
        reference_frame=home_copy.root
    ).bounding_box()
    milk.root.parent_connection.origin = (
        HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=box.center.x,
            y=box.center.y,
            z=box.max_z + 0.1,
            reference_frame=home_copy.root,
        )
    )

    surface = NamedWorld(world=home_copy).find_surface_under(item=milk)

    assert surface is cupboard


# %% doors and drawers
def test_doors_come_before_drawers(home: World) -> None:
    """
    The robot opens the first of them.
    """
    closures = NamedWorld(world=home).find_closures(identifier="refrigerator_1")

    assert [type(closure) for closure in closures] == [Door, Drawer]


def test_furniture_is_closed_until_one_door_stands_open(home_copy: World) -> None:
    """
    Furniture without doors and drawers is never closed.
    """
    named_world = NamedWorld(world=home_copy)
    [refrigerator] = home_copy.get_semantic_annotations_by_type(
        semantic_annotation_type=Fridge
    )
    [door] = refrigerator.doors
    was_closed = named_world.is_closed(identifier="refrigerator_1")

    door.movable_joint.position = door.movable_joint.dof.limits.upper.position

    assert was_closed
    assert not named_world.is_closed(identifier="refrigerator_1")
    assert not named_world.is_closed(identifier="desk_1")
