"""
Reading CRAM worlds into world graphs.
"""

from __future__ import annotations

import math

import pytest
from cramspeech.inference.exceptions import NotExactlyOneRobot
from cramspeech.inference.world_reader import (
    HouseholdItemType,
    WorldGraphReader,
)
from cramspeech.planning_core.world import (
    HouseholdItemNode,
    ObjectNode,
    PlaceCapability,
    RoomNode,
    WorldGraph,
)
from krrood.entity_query_language.utils import camel_case_to_words
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Vector3Dimensional,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.robots.minimal_robot import MinimalRobot
from semantic_digital_twin.robots.robot_parts import EndEffector
from semantic_digital_twin.semantic_annotations.mixins import HasRootBody
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Apple,
    Banana,
    Bathroom,
    Bed,
    Bedroom,
    Bowl,
    Cabinet,
    Chair,
    CounterTop,
    Cup,
    Desk,
    Door,
    Drawer,
    Floor,
    Handle,
    Kitchen,
    KitchenIsland,
    Laundryroom,
    LivingRoom,
    Milk,
    Oven,
    Room,
    Shelf,
    SideTable,
    Sink,
    Table,
    TrashCan,
    Wall,
)
from semantic_digital_twin.specifications.connections import (
    ScrewAxisConnectionSpecification,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import ScrewAxisConnection
from semantic_digital_twin.world_description.degree_of_freedom import (
    DegreeOfFreedomLimits,
)
from semantic_digital_twin.world_description.geometry import Scale
from typing_extensions import TypeVar

TItem = TypeVar("TItem", bound=HasRootBody)


# %% CRAM worlds
def add_box(
    *,
    world: World,
    item_class: type[TItem],
    name: str,
    center: tuple[float, float, float],
    size: tuple[float, float, float],
) -> TItem:
    """
    :param world: The world to add to.
    :param item_class: The class of the new item.
    :param name: The name of the new item.
    :param center: The center of the item in the world, in meters.
    :param size: The outer size of the item, in meters.
    :return: The new item, which is hollow if its class is a case.
    """
    return item_class.create_with_new_body_in_world(
        name=name,
        world=world,
        world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=center[0], y=center[1], z=center[2], reference_frame=world.root
        ),
        scale=Scale(x=size[0], y=size[1], z=size[2]),
    )


def add_hollow_item(
    *,
    world: World,
    item_class: type[HasRootBody],
    center: tuple[float, float, float],
    size: tuple[float, float, float],
    roll: float = 0.0,
) -> None:
    """
    :param world: The world to add to.
    :param item_class: The class of the new item, which can be any, not only a case.
    :param center: The center of the item in the world, in meters.
    :param size: The outer size of the item, in meters.
    :param roll: How far the item, which is open at its top, is turned over, in rad.
    """
    body = Drawer.get_default_root_kinematic_structure_entity_specification(
        name=item_class.__name__, scale=Scale(x=size[0], y=size[1], z=size[2])
    ).spawn(
        world=world,
        parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=center[0],
            y=center[1],
            z=center[2],
            roll=roll,
            reference_frame=world.root,
        ),
    )
    with world.modify_world():
        world.add_semantic_annotation(semantic_annotation=item_class(root=body))


def add_room(*, world: World, room_class: type[Room], center_x: float = 0.0) -> None:
    """
    :param world: The world to add to.
    :param room_class: The class of the new room, which has a square floor.
    :param center_x: Where the center of the room is on the x-axis, in meters.
    """
    floor = add_box(
        world=world,
        item_class=Floor,
        name=f"{room_class.__name__}_floor",
        center=(center_x, 0, -0.01),
        size=(4, 4, 0.02),
    )
    world.add_semantic_annotation(
        semantic_annotation=room_class(
            name=PrefixedName(name=room_class.__name__), floor=floor
        )
    )


def read_graph(*, world: World) -> WorldGraph:
    """
    :param world: The world to read.
    :return: Its rooms, places and objects.
    """
    return WorldGraphReader(world=world).read_world().world_graph


def create_furnished_world() -> World:
    """
    :return: A kitchen at negative x and a living room at positive x.

    The kitchen has an island and a cabinet with a drawer, which a counter top with a
    sink covers in part. The living room has a table, an oven in an open shelf and a door.
    """
    world = World.create_with_root_body(root_body_name="root")
    with world.modify_world():
        for room_class, x in ((Kitchen, -2.0), (LivingRoom, 2.0)):
            add_room(world=world, room_class=room_class, center_x=x)
        counter_top = add_box(
            world=world,
            item_class=CounterTop,
            name="counter_top",
            center=(-3, 0, 0.82),
            size=(0.6, 2, 0.04),
        )
        counter_top.add(
            part=add_box(
                world=world,
                item_class=Sink,
                name="sink",
                center=(-3, 0.7, 0.845),
                size=(0.4, 0.4, 0.01),
            )
        )
        cabinet = add_box(
            world=world,
            item_class=Cabinet,
            name="cabinet",
            center=(-3, 0, 0.4),
            size=(0.6, 3, 0.8),
        )
        drawer = add_box(
            world=world,
            item_class=Drawer,
            name="drawer",
            center=(-3, 0.5, 0.6),
            size=(0.5, 0.8, 0.2),
        )
        cabinet.add(part=drawer)
        drawer.add(
            part=add_box(
                world=world,
                item_class=Handle,
                name="handle",
                center=(-2.7, 0.5, 0.6),
                size=(0.05, 0.02, 0.1),
            )
        )
        island = KitchenIsland.create_with_new_body_in_world(
            name="island",
            world=world,
            world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=-1, reference_frame=world.root
            ),
        )
        island.add(
            part=add_box(
                world=world,
                item_class=CounterTop,
                name="island_top",
                center=(-1, 0, 0.82),
                size=(0.6, 1, 0.04),
            )
        )
        add_box(
            world=world,
            item_class=Table,
            name="table",
            center=(2, 0, 0.7),
            size=(1, 1, 0.04),
        )
        add_box(
            world=world,
            item_class=Shelf,
            name="shelf",
            center=(3, 1, 1),
            size=(0.4, 0.8, 2),
        )
        add_box(
            world=world,
            item_class=Oven,
            name="oven",
            center=(3, 1, 1.5),
            size=(0.3, 0.6, 0.4),
        )
        add_box(
            world=world,
            item_class=Door,
            name="door",
            center=(4, -1, 1),
            size=(0.04, 0.9, 2),
        )
        world.add_semantic_annotation(
            semantic_annotation=Bed(name=PrefixedName(name="bed_without_body"))
        )
    return world


def create_world_with_room(*, room_class: type[Room]) -> World:
    """
    :param room_class: The class of the room.
    :return: A world with nothing but one room.
    """
    world = World.create_with_root_body(root_body_name="root")
    with world.modify_world():
        add_room(world=world, room_class=room_class)
    return world


def test_rooms_and_furniture_of_a_world_become_places() -> None:
    """
    The drawer and the top of the island belong to their furniture, while the sink is a
    place of its own.

    Furniture without a door or a drawer does not open, and a bed without a body is left
    out. Every world with this content has the same graph.
    """
    graph, graph_of_second_world = (
        read_graph(world=create_furnished_world()) for _ in range(2)
    )

    surface = frozenset({PlaceCapability.SUPPORTING_SURFACE})
    assert graph == graph_of_second_world
    assert [room.identifier for room in graph.rooms] == ["kitchen_1", "living_room_1"]
    assert {
        place.identifier: (place.room_identifier, place.capabilities)
        for place in graph.places
    } == {
        "floor_1": ("kitchen_1", {PlaceCapability.FLOOR}),
        "floor_2": ("living_room_1", {PlaceCapability.FLOOR}),
        "counter_top_1": ("kitchen_1", surface),
        "sink_1": ("kitchen_1", frozenset()),
        "cabinet_1": ("kitchen_1", surface | {PlaceCapability.OPENABLE}),
        "kitchen_island_1": ("kitchen_1", surface),
        "table_1": ("living_room_1", surface),
        "shelf_1": ("living_room_1", surface),
        "oven_1": ("living_room_1", frozenset()),
    }
    assert not graph.objects


@pytest.mark.parametrize(
    ("center", "expected_place", "is_enclosed"),
    [
        pytest.param((-3, 0.5, 0.6), "cabinet_1", True, id="in a drawer"),
        pytest.param((-3, -0.5, 0.4), "cabinet_1", True, id="under a counter"),
        pytest.param((-3, 1.3, 0.85), "cabinet_1", False, id="on a cabinet"),
        pytest.param((-3, -0.5, 0.89), "counter_top_1", False, id="on a counter"),
        pytest.param((-3, 0.7, 0.9), "sink_1", False, id="in a sink"),
        pytest.param((-1, 0, 0.89), "kitchen_island_1", False, id="on an island"),
        pytest.param((2, 0, 0.77), "table_1", False, id="on a table"),
        pytest.param((2, 0, 0.8), "table_1", False, id="above a table"),
        pytest.param((2.54, 0, 0.77), "table_1", False, id="overhanging a table"),
        pytest.param((3, 1, 1), "shelf_1", False, id="in an open shelf"),
        pytest.param((3, 1, 1.5), "oven_1", False, id="in an oven in a shelf"),
        pytest.param((2, 0, 0.05), "floor_2", False, id="under a table"),
        pytest.param((-2, 1, 0.05), "floor_1", False, id="on the floor"),
        pytest.param((-4.5, 0, 0.1), "floor_1", False, id="beside every floor"),
    ],
)
def test_object_is_at_the_furniture_around_or_below_it(
    center: tuple[float, float, float], expected_place: str, is_enclosed: bool
) -> None:
    """
    Only an object inside furniture that opens is enclosed.
    """
    world = create_furnished_world()
    add_box(
        world=world, item_class=Apple, name="apple", center=center, size=(0.1, 0.1, 0.1)
    )

    graph = read_graph(world=world)

    assert graph.objects == (
        ObjectNode(
            identifier="apple_1",
            label="apple",
            category_labels=("fruit", "produce", "food"),
            place_identifier=expected_place,
            is_enclosed=is_enclosed,
        ),
    )


@pytest.mark.parametrize(
    "items",
    [
        pytest.param(((Apple, 2, 0.87), (Bowl, 2, 0.77)), id="on a bowl"),
        pytest.param(((Apple, 2, 0.9), (Bowl, 2, 0.77)), id="above a bowl"),
        pytest.param(
            ((Apple, 2, 0.8), (Apple, 2, 0.79)), id="overlapping a second apple"
        ),
        pytest.param(
            ((Banana, 2.54, 0.87), (Apple, 2.46, 0.77)),
            id="overhanging an apple at the edge",
        ),
    ],
)
def test_object_is_where_the_object_below_it_is(
    items: tuple[tuple[type[HasRootBody], float, float], ...],
) -> None:
    """
    An object that touches at most another one, or that overlaps it as when perception
    sees one apple twice, is at the table the other one stands on.
    """
    world = create_furnished_world()
    for index, (item_class, x, height) in enumerate(items):
        add_box(
            world=world,
            item_class=item_class,
            name=f"{item_class.__name__}_{index}",
            center=(x, 0, height),
            size=(0.1, 0.1, 0.1),
        )

    graph = read_graph(world=world)

    assert [item.place_identifier for item in graph.objects] == ["table_1", "table_1"]


@pytest.mark.parametrize(
    ("bowl_height", "bowl_center", "apple_center"),
    [
        pytest.param(0.1, (2, 0, 0.8), (2, 0, 0.775), id="bowl above the table"),
        pytest.param(
            0.3, (2.45, 0, 0.87), (2.54, 0, 0.745), id="apple past the table's edge"
        ),
    ],
)
def test_bowl_and_the_apple_in_it_are_at_the_table_below_the_bowl(
    bowl_height: float,
    bowl_center: tuple[float, float, float],
    apple_center: tuple[float, float, float],
) -> None:
    """
    The apple rests in the bowl, so the first body below the center of the bowl can be
    the apple, and the center of the apple can be below that of the bowl.
    """
    world = create_furnished_world()
    add_hollow_item(
        world=world, item_class=Bowl, center=bowl_center, size=(0.3, 0.3, bowl_height)
    )
    add_box(
        world=world,
        item_class=Apple,
        name="apple",
        center=apple_center,
        size=(0.04, 0.04, 0.04),
    )

    graph = read_graph(world=world)

    assert {item.identifier: item.place_identifier for item in graph.objects} == {
        "bowl_1": "table_1",
        "apple_1": "table_1",
    }


@pytest.mark.parametrize(
    ("center", "expected_place"),
    [
        pytest.param((0.3, 0, 0.05), "floor_1", id="on the floor"),
        pytest.param((-0.3, 0, 0.25), "side_table_1", id="on a side table"),
        pytest.param((0, 0, 0.75), "desk_1", id="on the desk"),
    ],
)
def test_object_under_a_desk_is_not_at_the_desk(
    center: tuple[float, float, float], expected_place: str
) -> None:
    """
    The space below a desk is no part of it, although its bounding box covers it.
    """
    world = create_world_with_room(room_class=Kitchen)
    add_hollow_item(
        world=world,
        item_class=Desk,
        center=(0, 0, 0.35),
        size=(1, 1, 0.7),
        roll=math.pi,
    )
    add_box(
        world=world,
        item_class=SideTable,
        name="side_table",
        center=(-0.3, 0, 0.1),
        size=(0.2, 0.2, 0.2),
    )
    add_box(
        world=world, item_class=Apple, name="apple", center=center, size=(0.1, 0.1, 0.1)
    )

    [apple] = read_graph(world=world).objects

    assert apple.place_identifier == expected_place


def test_object_in_a_sink_let_into_a_cabinet_is_at_the_sink() -> None:
    """
    The basin is in the bounding box of the cabinet too, but the sink is the smaller
    one.
    """
    world = create_world_with_room(room_class=Kitchen)
    add_box(
        world=world,
        item_class=Cabinet,
        name="cabinet",
        center=(0, 0, 0.4),
        size=(0.6, 2, 0.8),
    )
    add_hollow_item(
        world=world, item_class=Sink, center=(0, 0.6, 0.72), size=(0.4, 0.4, 0.18)
    )
    add_box(
        world=world,
        item_class=Apple,
        name="apple",
        center=(0, 0.6, 0.68),
        size=(0.08, 0.08, 0.08),
    )

    [apple] = read_graph(world=world).objects

    assert apple.place_identifier == "sink_1"


def test_drawer_without_furniture_around_it_opens_and_hides_what_is_inside() -> None:
    """
    A drawer that belongs to no furniture is a place of its own.
    """
    world = World.create_with_root_body(root_body_name="root")
    with world.modify_world():
        add_box(
            world=world,
            item_class=Drawer,
            name="drawer",
            center=(0, 0, 0.5),
            size=(0.5, 0.5, 0.2),
        )
        add_box(
            world=world,
            item_class=Apple,
            name="apple",
            center=(0, 0, 0.5),
            size=(0.05, 0.05, 0.05),
        )

    graph = read_graph(world=world)

    [drawer] = [place for place in graph.places if place.identifier == "drawer_1"]
    [apple] = graph.objects
    assert PlaceCapability.OPENABLE in drawer.capabilities
    assert (apple.place_identifier, apple.is_enclosed) == ("drawer_1", True)


def test_handle_that_is_no_part_of_anything_is_no_object() -> None:
    """
    A handle can be grasped, but the robot cannot fetch it.
    """
    world = World.create_with_root_body(root_body_name="root")
    with world.modify_world():
        add_box(
            world=world,
            item_class=Handle,
            name="handle",
            center=(0, 0, 0.5),
            size=(0.05, 0.02, 0.1),
        )

    assert read_graph(world=world).objects == ()


def test_object_above_something_that_is_no_furniture_is_on_the_floor() -> None:
    """
    The apple would land on the wall that stands on the table, not on the table.
    """
    world = create_furnished_world()
    add_box(
        world=world,
        item_class=Wall,
        name="wall",
        center=(2, 0, 0.97),
        size=(0.1, 0.5, 0.5),
    )
    add_box(
        world=world,
        item_class=Apple,
        name="apple",
        center=(2, 0, 1.4),
        size=(0.1, 0.1, 0.1),
    )

    [apple] = read_graph(world=world).objects

    assert apple.place_identifier == "floor_2"


@pytest.mark.parametrize(
    ("annotation_class", "capability"),
    [
        (Chair, PlaceCapability.SEAT),
        (Table, PlaceCapability.SUPPORTING_SURFACE),
        (TrashCan, PlaceCapability.TRASH_RECEPTACLE),
    ],
)
def test_furniture_can_be_used_for_what_its_class_is_for(
    annotation_class: type[HasRootBody], capability: PlaceCapability
) -> None:
    """
    Nothing but the class tells what a chair, a table and a trash can are for.
    """
    item_type = HouseholdItemType.from_annotation_class(
        annotation_class=annotation_class
    )

    assert item_type.capabilities == {capability}


def test_attached_object_is_at_the_furniture_it_is_attached_to() -> None:
    """
    The attachment counts even if the object touches nothing, but it does not enclose
    the object.
    """
    world = create_furnished_world()
    [cabinet] = [
        annotation
        for annotation in world.get_semantic_annotations_by_type(
            semantic_annotation_type=Cabinet
        )
        if not isinstance(annotation, Shelf)
    ]
    milk = add_box(
        world=world,
        item_class=Milk,
        name="milk",
        center=(-3, 0, 1.5),
        size=(0.1, 0.1, 0.1),
    )
    with world.modify_world():
        cabinet.add_object(stored_object=milk)

    graph = read_graph(world=world)

    [item] = graph.objects
    assert item.place_identifier == "cabinet_1"
    assert not item.is_enclosed


@pytest.mark.parametrize(
    ("root_position", "expected_place"),
    [
        pytest.param((2, 0, 2.77), "table_1", id="on a table"),
        pytest.param((3, 1, 3), "shelf_1", id="in a shelf"),
    ],
)
def test_geometry_below_the_root_of_an_object_counts(
    root_position: tuple[float, float, float], expected_place: str
) -> None:
    """
    The root of the milk has no geometry, and its carton is two meters below the root.
    """
    world = create_furnished_world()
    milk = Milk.create_with_new_body_in_world(
        name="milk",
        world=world,
        world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=root_position[0],
            y=root_position[1],
            z=root_position[2],
            reference_frame=world.root,
        ),
    )
    Milk.get_default_root_kinematic_structure_entity_specification(
        name="carton", scale=Scale(x=0.1, y=0.1, z=0.1)
    ).spawn(
        world=world,
        parent=milk.root,
        parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            z=-2, reference_frame=milk.root
        ),
    )

    graph = read_graph(world=world)

    assert [item.place_identifier for item in graph.objects] == [expected_place]


@pytest.mark.parametrize("room_class", [Bathroom, Bedroom, Laundryroom, Room])
def test_every_room_has_the_kind_of_its_class(room_class: type[Room]) -> None:
    """
    The kind is the class name in the words of a person.
    """
    world = create_world_with_room(room_class=room_class)

    [room] = read_graph(world=world).rooms

    assert room.kind == camel_case_to_words(room_class.__name__)


def test_world_without_rooms_is_one_apartment() -> None:
    """
    An object without geometry is at no furniture, so it lies on the floor.
    """
    world = World.create_with_root_body(root_body_name="root")
    Cup.create_with_new_body_in_world(name="cup", world=world)

    graph = read_graph(world=world)

    assert graph.rooms == (RoomNode(identifier="apartment_1", kind="apartment"),)
    assert [item.place_identifier for item in graph.objects] == ["floor_1"]


# %% the robot and what stands open
def add_robot(*, world: World, x: float) -> None:
    """
    :param world: The world to add to.
    :param x: Where the new robot stands on the x-axis, in meters.
    """
    body = add_box(
        world=world, item_class=Cup, name="base", center=(x, 1, 0.1), size=(0.1,) * 3
    ).root
    MinimalRobot.from_branch_in_world(branch_root=body)


@pytest.mark.parametrize(
    ("x", "room_identifier"), [(-2.0, "kitchen_1"), (2.0, "living_room_1")]
)
def test_snapshot_says_in_which_room_the_robot_stands(
    x: float, room_identifier: str
) -> None:
    """
    The robot is in the room whose floor is closest to its root.
    """
    world = create_furnished_world()
    add_robot(world=world, x=x)

    snapshot = WorldGraphReader(world=world).read_snapshot()

    assert snapshot.robot_location == room_identifier


@pytest.mark.parametrize(
    ("limits", "position", "open_containers"),
    [
        ((0.0, 0.4), 0.0, frozenset()),
        ((0.0, 0.4), 0.35, frozenset()),
        ((0.0, 0.4), 0.4, frozenset({"cabinet_1"})),
        ((-0.4, 0.0), 0.0, frozenset()),
        ((-0.4, 0.0), -0.4, frozenset({"cabinet_1"})),
        ((0.0, 0.0), 0.0, frozenset()),
        ((None, None), 0.4, frozenset()),
    ],
)
def test_furniture_is_open_only_once_its_drawer_is_almost_fully_out(
    limits: tuple[float | None, float | None],
    position: float,
    open_containers: frozenset[str],
) -> None:
    """
    A drawer that is not quite open still counts as closed, and so does one at position
    zero, whichever way its joint opens, and one that cannot move or has no limits.
    """
    world = create_furnished_world()
    add_robot(world=world, x=-2.0)
    [drawer] = world.get_semantic_annotations_by_type(semantic_annotation_type=Drawer)
    lower_position, upper_position = limits
    joint = drawer.mount_on_movable_joint(
        connection_specification=ScrewAxisConnectionSpecification(
            screw_axis=ScrewAxisConnection.create_prismatic_screw_axis(
                axis=Vector3Dimensional.X()
            ),
            dof_limits=DegreeOfFreedomLimits.from_position_range_and_speed(
                lower_position=lower_position,
                upper_position=upper_position,
                maximum_speed=1.0,
            ),
        )
    )
    joint.position = position

    snapshot = WorldGraphReader(world=world).read_snapshot()

    assert snapshot.open_containers == open_containers


def test_two_rooms_of_one_class_stay_apart() -> None:
    """
    Each table is in its own bedroom, and the robot stands in the first one.
    """
    world = World.create_with_root_body(root_body_name="root")
    with world.modify_world():
        for x in (-2.0, 2.0):
            add_room(world=world, room_class=Bedroom, center_x=x)
            add_box(
                world=world,
                item_class=Table,
                name=f"table_{x}",
                center=(x, 0, 0.7),
                size=(1, 1, 0.04),
            )
    add_robot(world=world, x=-2.0)

    snapshot = WorldGraphReader(world=world).read_snapshot()

    assert {
        place.identifier: place.room_identifier
        for place in snapshot.world_graph.places
        if place.label == "table"
    } == {"table_1": "bedroom_1", "table_2": "bedroom_2"}
    assert snapshot.robot_location == "bedroom_1"


@pytest.mark.parametrize("robot_count", [0, 2])
def test_snapshot_needs_exactly_one_robot(robot_count: int) -> None:
    """
    Without a robot, or with several, nothing says whose location the plan starts at.
    """
    world = create_furnished_world()
    for x in range(robot_count):
        add_robot(world=world, x=float(x))

    with pytest.raises(NotExactlyOneRobot):
        WorldGraphReader(world=world).read_snapshot()


# %% held objects
def put_apple_into_a_gripper(*, world: World) -> None:
    """
    Hang a new apple below the tool frame of a gripper, as a pick-up attaches it.

    :param world: A world with a robot.
    """
    gripper = world.get_semantic_annotations_by_type(
        semantic_annotation_type=EndEffector
    )[0]
    apple = Apple.create_with_new_body_in_world(
        name="apple",
        world=world,
        world_root_T_self=world.compute_forward_kinematics(
            root=world.root, tip=gripper.tool_frame
        ),
        scale=Scale(x=0.07, y=0.07, z=0.07),
    )
    world.move_branch(branch_root=apple.root, new_parent=gripper.tool_frame)


def test_object_in_a_gripper_is_held_at_no_place(
    pr2_world_copy: World,
) -> None:
    """
    The apple is held instead of lying on the floor below the robot.
    """
    put_apple_into_a_gripper(world=pr2_world_copy)

    graph = read_graph(world=pr2_world_copy)

    apple_type = HouseholdItemType.from_annotation_class(annotation_class=Apple)
    assert graph.objects == ()
    assert graph.held_objects == (
        HouseholdItemNode(
            identifier="apple_1",
            label=apple_type.label,
            category_labels=apple_type.category_labels,
        ),
    )
