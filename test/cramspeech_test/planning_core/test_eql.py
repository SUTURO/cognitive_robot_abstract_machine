"""
Asking a world what is where with queries of the entity query language.
"""

from __future__ import annotations

from dataclasses import replace

import pytest
from cramspeech.planning_core.eql import EqlQuery, WorldQueryEngine
from cramspeech.planning_core.world import (
    HouseholdItemNode,
    ObjectNode,
    PlaceCapability,
    PlaceNode,
    RoomKind,
    RoomNode,
    WorldGraph,
    WorldSnapshot,
)


# %% world
@pytest.fixture
def world_graph() -> WorldGraph:
    """
    :return: A kitchen and a bedroom that both have a table with fruit, and a fridge
        with an object on top and an object inside.
    """
    surface = frozenset({PlaceCapability.SUPPORTING_SURFACE})
    return WorldGraph(
        rooms=(
            RoomNode(identifier="kitchen_1", kind=RoomKind.KITCHEN),
            RoomNode(identifier="bedroom_1", kind=RoomKind.BEDROOM),
        ),
        places=(
            PlaceNode(
                identifier="side_table_1",
                label="side table",
                category_labels=("table", "furniture"),
                room_identifier="kitchen_1",
                capabilities=surface,
            ),
            PlaceNode(
                identifier="desk_1",
                label="desk",
                category_labels=("table", "furniture"),
                room_identifier="bedroom_1",
                capabilities=surface,
            ),
            PlaceNode(
                identifier="fridge_1",
                label="fridge",
                category_labels=("cabinet", "furniture"),
                room_identifier="kitchen_1",
                capabilities=surface | {PlaceCapability.OPENABLE},
            ),
        ),
        objects=(
            ObjectNode(
                identifier="apple_1",
                label="apple",
                category_labels=("fruit", "food"),
                place_identifier="side_table_1",
            ),
            ObjectNode(
                identifier="knife_1", label="knife", place_identifier="side_table_1"
            ),
            ObjectNode(
                identifier="orange_1",
                label="orange",
                category_labels=("fruit", "food"),
                place_identifier="desk_1",
            ),
            ObjectNode(identifier="bowl_1", label="bowl", place_identifier="fridge_1"),
            ObjectNode(
                identifier="tomato_1",
                label="tomato",
                category_labels=("fruit", "food"),
                place_identifier="fridge_1",
                is_enclosed=True,
            ),
        ),
    )


@pytest.fixture
def snapshot(world_graph: WorldGraph) -> WorldSnapshot:
    """
    :return: The world while the fridge is closed and the robot is in the kitchen.
    """
    return WorldSnapshot(world_graph=world_graph, robot_location="kitchen_1")


# %% answers
@pytest.mark.parametrize(
    ("eql", "expected_text"),
    [
        (
            "an(entity(room))",
            "kitchen_1: side_table_1, fridge_1 [closed]\nbedroom_1: desk_1",
        ),
        (
            "an(entity(room).where(contains(room.names, 'Kitchen')))",
            "kitchen_1: side_table_1, fridge_1 [closed]",
        ),
        (
            "an(entity(place).where(contains(place.names, 'fridge_1')))",
            "kitchen_1: fridge_1 [closed] (bowl_1)",
        ),
        (
            "an(entity(place).where(contains(place.names, 'side table')))",
            "kitchen_1: side_table_1 (apple_1, knife_1)",
        ),
        (
            "an(entity(place).where(contains(place.names, 'table')))",
            "kitchen_1: side_table_1 (apple_1, knife_1)\nbedroom_1: desk_1 (orange_1)",
        ),
        (
            "an(entity(place).where(contains(place.names, 'table'), "
            "contains(place.room.names, 'bedroom')))",
            "bedroom_1: desk_1 (orange_1)",
        ),
        (
            "an(entity(place).where(contains(place.capabilities, 'openable')))",
            "kitchen_1: fridge_1 [closed] (bowl_1)",
        ),
        (
            "an(entity(place).where(contains(place.names, 'fridge'), "
            "place.is_open == False))",
            "kitchen_1: fridge_1 [closed] (bowl_1)",
        ),
        (
            "an(entity(place).where(contains(place.names, 'fridge'), "
            "place.is_open != False))",
            "No matches.",
        ),
        (
            "an(entity(place).where(or_(contains(place.names, 'desk'), "
            "contains(place.names, 'fridge'))))",
            "bedroom_1: desk_1 (orange_1)\nkitchen_1: fridge_1 [closed] (bowl_1)",
        ),
        (
            "an(entity(place).where(contains(place.room.names, 'kitchen'), "
            "not_(contains(place.names, 'table'))))",
            "kitchen_1: fridge_1 [closed] (bowl_1)",
        ),
        (
            "an(entity(place).where(and_(contains(place.names, 'table'), "
            "contains(place.room.names, 'kitchen'))))",
            "kitchen_1: side_table_1 (apple_1, knife_1)",
        ),
        (
            "an(entity(item).where(contains(item.names, 'apple')))",
            "kitchen_1: side_table_1 (apple_1)",
        ),
        (
            "an(entity(item).where(contains(item.names, 'fruit')))",
            "kitchen_1: side_table_1 (apple_1)\nbedroom_1: desk_1 (orange_1)",
        ),
        (
            "an(entity(item).where(contains(item.names, 'fruit'), "
            "contains(item.room.names, 'kitchen')))",
            "kitchen_1: side_table_1 (apple_1)",
        ),
        (
            "an(entity(item).where(contains(item.place.capabilities, 'openable')))",
            "kitchen_1: fridge_1 [closed] (bowl_1)",
        ),
        (
            "an(entity(item).where(contains(item.names, 'object'), "
            "contains(item.room.names, 'bedroom')))",
            "bedroom_1: desk_1 (orange_1)",
        ),
        ("an(entity(item).where(contains(item.names, 'tomato')))", "No matches."),
    ],
)
def test_query_answers_with_the_matching_rooms_places_and_items(
    snapshot: WorldSnapshot, eql: str, expected_text: str
) -> None:
    """
    Rooms, places and items are found by their identifier, their type and their more
    general types, whatever the case of the word.

    An item inside the closed fridge is in no answer.
    """
    answer = WorldQueryEngine(snapshot=snapshot).answer_query(query=EqlQuery(eql=eql))

    assert answer == expected_text


def test_open_container_shows_what_is_inside(snapshot: WorldSnapshot) -> None:
    """
    The tomato inside the fridge is visible once the fridge is open.
    """
    opened = replace(snapshot, open_containers=frozenset({"fridge_1"}))

    answer = WorldQueryEngine(snapshot=opened).answer_query(
        query=EqlQuery(eql="an(entity(place).where(contains(place.names, 'fridge')))")
    )

    assert answer == "kitchen_1: fridge_1 [open] (bowl_1, tomato_1)"


@pytest.mark.parametrize(
    ("eql", "expected_text"),
    [
        (
            "an(entity(item).where(contains(item.names, 'apple')))",
            "kitchen_1: side_table_1 (apple_1)\nholding: cup_1",
        ),
        (
            "an(entity(item).where(contains(item.names, 'cup')))",
            "No matches.\nholding: cup_1",
        ),
        (
            "an(entity(place).where(contains(place.names, 'desk')))",
            "bedroom_1: desk_1 (orange_1)",
        ),
    ],
)
def test_only_an_answer_about_items_says_what_the_robot_holds(
    snapshot: WorldSnapshot, eql: str, expected_text: str
) -> None:
    """
    The held cup is at no place, so it never is a match.
    """
    cup = HouseholdItemNode(identifier="cup_1", label="cup")
    holding = replace(
        snapshot, world_graph=replace(snapshot.world_graph, held_objects=(cup,))
    )

    answer = WorldQueryEngine(snapshot=holding).answer_query(query=EqlQuery(eql=eql))

    assert answer == expected_text


# %% what an answer reveals
def test_answer_stops_at_the_maximum_and_reveals_only_what_it_names(
    snapshot: WorldSnapshot,
) -> None:
    """
    The answer says how many matches are missing, and the desk among them stays unknown.
    """
    engine = WorldQueryEngine(
        snapshot=replace(snapshot, robot_location="bedroom_1"),
        maximum_returned_matches=1,
    )

    answer = engine.answer_query(
        query=EqlQuery(eql="an(entity(place).where(contains(place.names, 'table')))")
    )

    assert answer == "kitchen_1: side_table_1 (apple_1, knife_1)\nMore matches: 1"
    assert engine.revealed_location_identifiers == {
        "bedroom_1",
        "kitchen_1",
        "side_table_1",
    }
