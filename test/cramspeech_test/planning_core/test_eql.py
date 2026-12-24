"""
Asking a world what is where with queries of the entity query language.
"""

from __future__ import annotations

from dataclasses import replace

import pytest
from cramspeech.planning_core.eql import AnswerText, EqlQuery, WorldQueryEngine
from cramspeech.planning_core.exceptions import UnsupportedQuerySyntax
from cramspeech.planning_core.world import (
    HouseholdItemNode,
    ObjectNode,
    PlaceCapability,
    PlaceNode,
    RoomNode,
    WorldGraph,
    WorldSnapshot,
)


# %% world
@pytest.fixture
def world_graph() -> WorldGraph:
    """
    :return: A kitchen and a bedroom that both have a table with fruit, an empty
        hallway, and a fridge with an object on top and an object inside.
    """
    surface = frozenset({PlaceCapability.SUPPORTING_SURFACE})
    return WorldGraph(
        rooms=(
            RoomNode(identifier="kitchen_1", kind="kitchen"),
            RoomNode(identifier="bedroom_1", kind="bedroom"),
            RoomNode(identifier="hallway_1", kind="hallway"),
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
    ("query_text", "expected_text"),
    [
        (
            "an(entity(room))",
            "kitchen_1: side_table_1, fridge_1 [closed]\nbedroom_1: desk_1\nhallway_1",
        ),
        (
            "an(entity(room).where(contains(room.names, 'Kitchen_1')))",
            "kitchen_1: side_table_1, fridge_1 [closed]",
        ),
        (
            "an(entity(place).where(contains(place.names, 'fridge_1')))",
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
            AnswerText.NO_MATCHES,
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
            "an(entity(item).where(contains(item.place.capabilities, 'openable')))",
            "kitchen_1: fridge_1 [closed] (bowl_1)",
        ),
        (
            "an(entity(item).where(contains(item.names, 'object'), "
            "contains(item.room.names, 'kitchen')))",
            "kitchen_1: side_table_1 (apple_1, knife_1), fridge_1 [closed] (bowl_1)",
        ),
    ],
)
def test_query_answers_with_the_matching_rooms_places_and_items(
    snapshot: WorldSnapshot, query_text: str, expected_text: str
) -> None:
    """
    Rooms, places and items are found by their identifier, their type and their more
    general types, whatever the case of the word.

    An item inside the closed fridge is in no answer.
    """
    answer = WorldQueryEngine(snapshot=snapshot).answer_query(
        query=EqlQuery(query_text=query_text)
    )

    assert answer == expected_text


def test_open_container_shows_what_is_inside(snapshot: WorldSnapshot) -> None:
    """
    The tomato inside the fridge is visible once the fridge is open.
    """
    opened = replace(snapshot, open_containers=frozenset({"fridge_1"}))

    answer = WorldQueryEngine(snapshot=opened).answer_query(
        query=EqlQuery(
            query_text="an(entity(place).where(contains(place.names, 'fridge')))"
        )
    )

    assert answer == "kitchen_1: fridge_1 [open] (bowl_1, tomato_1)"


@pytest.mark.parametrize(
    ("query_text", "expected_text"),
    [
        (
            "an(entity(item).where(contains(item.names, 'apple')))",
            "kitchen_1: side_table_1 (apple_1)\nholding: cup_1",
        ),
        (
            "an(entity(item).where(contains(item.names, 'cup')))",
            f"{AnswerText.NO_MATCHES}\nholding: cup_1",
        ),
        (
            "an(entity(place).where(contains(place.names, 'desk')))",
            "bedroom_1: desk_1 (orange_1)",
        ),
        (
            "an(entity(room).where(contains(room.names, 'hallway')))",
            "hallway_1",
        ),
    ],
)
def test_only_an_answer_about_items_says_what_the_robot_holds(
    snapshot: WorldSnapshot, query_text: str, expected_text: str
) -> None:
    """
    The held cup is at no place, so it never is a match.
    """
    cup = HouseholdItemNode(identifier="cup_1", label="cup")
    holding = replace(
        snapshot, world_graph=replace(snapshot.world_graph, held_objects=(cup,))
    )

    answer = WorldQueryEngine(snapshot=holding).answer_query(
        query=EqlQuery(query_text=query_text)
    )

    assert answer == expected_text


def test_a_word_finds_a_name_whatever_the_case(world_graph: WorldGraph) -> None:
    """
    The names of a world may be written with capitals, as may the words of the model.
    """
    capitals = replace(
        world_graph,
        rooms=(RoomNode(identifier="Kitchen_1", kind="Kitchen"),),
        places=(
            PlaceNode(
                identifier="Side_Table_1",
                label="Side Table",
                room_identifier="Kitchen_1",
            ),
        ),
        objects=(
            ObjectNode(
                identifier="Apple_1", label="Apple", place_identifier="Side_Table_1"
            ),
        ),
    )
    engine = WorldQueryEngine(
        snapshot=WorldSnapshot(world_graph=capitals, robot_location="Kitchen_1")
    )

    answers = [
        engine.answer_query(query=EqlQuery(query_text=query_text))
        for query_text in (
            "an(entity(room).where(contains(room.names, 'kitchen')))",
            "an(entity(place).where(contains(place.names, 'SIDE TABLE')))",
            "an(entity(item).where(contains(item.names, 'apple')))",
        )
    ]

    assert answers == [
        "Kitchen_1: Side_Table_1",
        "Kitchen_1: Side_Table_1 (Apple_1)",
        "Kitchen_1: Side_Table_1 (Apple_1)",
    ]


# %% queries that are none
@pytest.mark.parametrize(
    "query_text",
    [
        "an(entity(person))",
        "an(entity(place).where(place.open == True))",
        "an(entity(place).where(contains(place.names, 'a') and place.is_open == True))",
        "an(entity(place).where(place.is_open == True == True))",
    ],
)
def test_a_query_with_unknown_syntax_is_an_error(
    snapshot: WorldSnapshot, query_text: str
) -> None:
    """
    No part of a query is skipped silently, which would change what the query asks.
    """
    with pytest.raises(UnsupportedQuerySyntax):
        WorldQueryEngine(snapshot=snapshot).answer_query(
            query=EqlQuery(query_text=query_text)
        )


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
        query=EqlQuery(
            query_text="an(entity(place).where(contains(place.names, 'table')))"
        )
    )

    assert answer == "kitchen_1: side_table_1 (apple_1, knife_1)\nMore matches: 1"
    assert engine.revealed_location_identifiers == {
        "bedroom_1",
        "kitchen_1",
        "side_table_1",
    }
