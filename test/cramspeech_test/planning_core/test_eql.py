"""
Asking a world what is where with queries of the entity query language.
"""

from __future__ import annotations

import pytest
from cramspeech.inference.named_world import NamedWorld
from cramspeech.planning_core.eql import AnswerText, EqlQuery, WorldQueryEngine
from cramspeech.planning_core.exceptions import UnsupportedQuerySyntax
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Vector3Dimensional,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.datastructures.soft_trunk import SoftEndEffector
from semantic_digital_twin.robots.minimal_robot import MinimalRobot
from semantic_digital_twin.semantic_annotations.mixins import HasRootBody
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Apple,
    Bedroom,
    Bowl,
    Cup,
    Door,
    Floor,
    Fridge,
    Handle,
    Kitchen,
    Knife,
    Orange,
    Room,
    RoomWithWallsAndDoors,
    SideTable,
    Tomato,
)
from semantic_digital_twin.specifications.connections import (
    ScrewAxisConnectionSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import ScrewAxisConnection
from semantic_digital_twin.world_description.degree_of_freedom import (
    DegreeOfFreedomLimits,
)
from semantic_digital_twin.world_description.geometry import Scale


# %% world
def add_box[TItem: HasRootBody](
    *,
    world: World,
    item_class: type[TItem],
    name: str,
    center: tuple[float, float, float],
    size: tuple[float, float, float],
) -> TItem:
    """
    Create a box-shaped annotation in ``world`` at ``center`` with ``size``.
    """
    return item_class.create_with_new_body_in_world(
        name=name,
        world=world,
        world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=center[0], y=center[1], z=center[2], reference_frame=world.root
        ),
        scale=Scale(x=size[0], y=size[1], z=size[2]),
    )


def add_room(
    *,
    world: World,
    room_class: type[Room],
    center_x: float,
    room_type: str | None = None,
) -> Room:
    """
    Add a room annotation with a square floor centered at ``center_x``.
    """
    floor = add_box(
        world=world,
        item_class=Floor,
        name=f"{(room_type or room_class.__name__).lower()}_floor",
        center=(center_x, 0.0, -0.05),
        size=(4.0, 4.0, 0.1),
    )
    room = (
        RoomWithWallsAndDoors(floor=floor, room_type=room_type)
        if room_type is not None
        else room_class(floor=floor)
    )
    with world.modify_world():
        world.add_semantic_annotation(semantic_annotation=room)
    return room


def add_robot(*, world: World, center_x: float) -> MinimalRobot:
    """
    Add a minimal robot with a soft end effector standing at ``center_x``.
    """
    base = BodySpecification(
        name="robot_base",
        parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=center_x, y=-1.5, z=0.1, reference_frame=world.root
        ),
    ).spawn(world=world)
    robot = MinimalRobot.from_branch_in_world(branch_root=base)
    gripper = BodySpecification(name="gripper").spawn(world=world)
    with world.modify_world():
        world.add_semantic_annotation(
            semantic_annotation=SoftEndEffector(
                name=PrefixedName(name="gripper"), root=gripper, tool_frame=gripper
            )
        )
    return robot


def build_household_world(*, robot_x: float = 0.0) -> tuple[World, Door]:
    """
    Build a kitchen, bedroom and hallway with furniture, visible items and a tomato
    enclosed inside a closed fridge.
    """
    world = World.create_with_root_body(root_body_name="root")
    add_room(world=world, room_class=Kitchen, center_x=0.0)
    add_room(world=world, room_class=Bedroom, center_x=6.0)
    add_room(
        world=world,
        room_class=RoomWithWallsAndDoors,
        center_x=12.0,
        room_type="hallway",
    )
    add_robot(world=world, center_x=robot_x)
    add_box(
        world=world,
        item_class=SideTable,
        name="side_table",
        center=(-0.8, 0.0, 0.25),
        size=(0.8, 0.6, 0.5),
    )
    add_box(
        world=world,
        item_class=Apple,
        name="apple",
        center=(-0.95, 0.0, 0.55),
        size=(0.08, 0.08, 0.1),
    )
    add_box(
        world=world,
        item_class=Knife,
        name="knife",
        center=(-0.65, 0.0, 0.52),
        size=(0.05, 0.15, 0.04),
    )
    add_box(
        world=world,
        item_class=SideTable,
        name="desk",
        center=(6.0, 0.0, 0.25),
        size=(0.8, 0.6, 0.5),
    )
    add_box(
        world=world,
        item_class=Orange,
        name="orange",
        center=(6.0, 0.0, 0.55),
        size=(0.08, 0.08, 0.1),
    )
    fridge = add_box(
        world=world,
        item_class=Fridge,
        name="fridge",
        center=(0.8, 0.0, 0.5),
        size=(0.6, 0.6, 1.0),
    )
    door = add_box(
        world=world,
        item_class=Door,
        name="fridge_door",
        center=(1.12, 0.0, 0.5),
        size=(0.04, 0.6, 1.0),
    )
    handle = add_box(
        world=world,
        item_class=Handle,
        name="fridge_handle",
        center=(1.16, 0.2, 0.5),
        size=(0.04, 0.04, 0.15),
    )
    with world.modify_world():
        door.add(part=handle)
        door.mount_on_movable_joint(
            connection_specification=ScrewAxisConnectionSpecification(
                screw_axis=ScrewAxisConnection.create_revolute_screw_axis(
                    axis=Vector3Dimensional.Z()
                ),
                dof_limits=DegreeOfFreedomLimits.from_position_range_and_speed(
                    lower_position=0.0, upper_position=1.5, maximum_speed=1.0
                ),
            )
        )
        fridge.add(part=door)
    add_box(
        world=world,
        item_class=Bowl,
        name="bowl",
        center=(0.8, 0.0, 1.05),
        size=(0.15, 0.15, 0.1),
    )
    add_box(
        world=world,
        item_class=Tomato,
        name="tomato",
        center=(0.8, 0.0, 0.5),
        size=(0.08, 0.08, 0.08),
    )
    return world, door


@pytest.fixture
def household() -> tuple[World, Door]:
    """
    :return: A household world with the fridge closed and the robot in the kitchen.
    """
    return build_household_world(robot_x=0.0)


@pytest.fixture
def named_world(household: tuple[World, Door]) -> NamedWorld:
    """
    :return: Live :class:`NamedWorld` over :func:`household`.
    """
    world, _ = household
    return NamedWorld(world=world)


# %% answers
@pytest.mark.parametrize(
    ("query_text", "expected_text"),
    [
        (
            "an(entity(room))",
            "kitchen_1: floor_1, side_table_1, fridge_1 [closed]\n"
            "bedroom_1: floor_2, desk_1\n"
            "hallway_1: floor_3",
        ),
        (
            "an(entity(room).where(contains(room.names, 'Kitchen_1')))",
            "kitchen_1: floor_1, side_table_1, fridge_1 [closed]",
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
            "not_(contains(place.names, 'table')), "
            "not_(contains(place.names, 'floor'))))",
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
    named_world: NamedWorld, query_text: str, expected_text: str
) -> None:
    """
    Rooms, places and items are found by their identifier, their type and their more
    general types, whatever the case of the word.

    An item inside the closed fridge is in no answer.
    """
    answer = WorldQueryEngine(named_world=named_world).answer_query(
        query=EqlQuery(query_text=query_text)
    )

    assert answer == expected_text


def test_open_container_shows_what_is_inside(household: tuple[World, Door]) -> None:
    """
    The tomato inside the fridge is visible once the fridge is open.
    """
    world, door = household
    door.movable_joint.position = door.movable_joint.dof.limits.upper.position

    answer = WorldQueryEngine(named_world=NamedWorld(world=world)).answer_query(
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
            "hallway_1: floor_3",
        ),
    ],
)
def test_only_an_answer_about_items_says_what_the_robot_holds(
    household: tuple[World, Door], query_text: str, expected_text: str
) -> None:
    """
    The held cup is at no place, so it never is a match.
    """
    world, _ = household
    gripper = world.get_body_by_name(name="gripper")
    cup = add_box(
        world=world,
        item_class=Cup,
        name="held_cup",
        center=(0.0, 0.0, 1.5),
        size=(0.08, 0.08, 0.1),
    )
    world.move_branch(branch_root=cup.root, new_parent=gripper)

    answer = WorldQueryEngine(named_world=NamedWorld(world=world)).answer_query(
        query=EqlQuery(query_text=query_text)
    )

    assert answer == expected_text


def test_a_word_finds_a_name_whatever_the_case() -> None:
    """
    The names of a world may be written with capitals, as may the words of the model.
    """
    world = World.create_with_root_body(root_body_name="root")
    add_room(world=world, room_class=Kitchen, center_x=0.0)
    add_robot(world=world, center_x=0.0)
    add_box(
        world=world,
        item_class=SideTable,
        name="Side_Table",
        center=(0.0, 0.0, 0.25),
        size=(0.8, 0.6, 0.5),
    )
    add_box(
        world=world,
        item_class=Apple,
        name="Apple",
        center=(0.0, 0.0, 0.55),
        size=(0.08, 0.08, 0.1),
    )
    engine = WorldQueryEngine(named_world=NamedWorld(world=world))

    answers = [
        engine.answer_query(query=EqlQuery(query_text=query_text))
        for query_text in (
            "an(entity(room).where(contains(room.names, 'KITCHEN')))",
            "an(entity(place).where(contains(place.names, 'SIDE TABLE')))",
            "an(entity(item).where(contains(item.names, 'APPLE')))",
        )
    ]

    assert answers == [
        "kitchen_1: floor_1, Side_Table_1",
        "kitchen_1: Side_Table_1 (apple_1)",
        "kitchen_1: Side_Table_1 (apple_1)",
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
    named_world: NamedWorld, query_text: str
) -> None:
    """
    No part of a query is skipped silently, which would change what the query asks.
    """
    with pytest.raises(UnsupportedQuerySyntax):
        WorldQueryEngine(named_world=named_world).answer_query(
            query=EqlQuery(query_text=query_text)
        )


# %% what an answer reveals
def test_answer_stops_at_the_maximum_and_reveals_only_what_it_names() -> None:
    """
    The answer says how many matches are missing, and the desk among them stays unknown.
    """
    world, _ = build_household_world(robot_x=6.0)
    engine = WorldQueryEngine(
        named_world=NamedWorld(world=world),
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
