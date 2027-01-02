"""
Tests for :class:`NamedWorld` over live CRAM worlds.
"""

from __future__ import annotations

import pytest
from cramspeech.inference.exceptions import NotExactlyOneRobot, RobotNotInAnyRoom
from cramspeech.inference.named_world import NamedWorld, PlaceCapability
from krrood.entity_query_language.factories import (
    an,
    and_,
    contains,
    entity,
    variable_from,
)
from krrood.entity_query_language.predicate import symbolic_function
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Vector3Dimensional,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.datastructures.soft_trunk import SoftEndEffector
from semantic_digital_twin.predefined_maps.kitchen_environment import KitchenEnvironment
from semantic_digital_twin.reasoning.queries import (
    find_furniture_of_object,
    find_the_room_of_an_object,
    is_inside_furniture,
    is_open,
)
from semantic_digital_twin.reasoning.robot_predicates import is_annotation_held
from semantic_digital_twin.robots.minimal_robot import MinimalRobot
from semantic_digital_twin.semantic_annotations.mixins import HasRootBody
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Apple,
    Bathroom,
    Bedroom,
    Chair,
    Cup,
    Cupboard,
    Drawer,
    Floor,
    Handle,
    Kitchen,
    Laundryroom,
    LivingRoom,
    Milk,
    Room,
    RoomWithWallsAndDoors,
    SideTable,
    Sink,
    Table,
    TrashCan,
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


# %% helpers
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


def add_room(*, world: World, room_class: type[Room], center_x: float = 0.0) -> Room:
    """
    Add a room annotation with a square floor centered at ``center_x``.
    """
    floor = add_box(
        world=world,
        item_class=Floor,
        name=f"{room_class.__name__.lower()}_floor",
        center=(center_x, 1.0, -0.05),
        size=(3.0, 3.0, 0.1),
    )
    room = room_class(floor=floor)
    with world.modify_world():
        world.add_semantic_annotation(semantic_annotation=room)
    return room


def create_kitchen_without_urdfs() -> World:
    """
    Build the kitchen rooms, walls and furniture without external URDF assets.
    """
    environment = KitchenEnvironment()
    world = World.create_with_root_body(root_body_name="root")
    with world.modify_world():
        environment._build_environment_rooms(world=world)
        environment._build_environment_walls(world=world)
        environment._build_environment_furniture(world=world)
    return world


def add_robot(*, world: World, x: float) -> MinimalRobot:
    """
    Add a minimal robot annotation positioned at ``x`` along the world x-axis.
    """
    body = add_box(
        world=world, item_class=Cup, name="base", center=(x, 1.0, 0.1), size=(0.1,) * 3
    ).root
    return MinimalRobot.from_branch_in_world(branch_root=body)


# %% unified naming
@pytest.mark.parametrize(
    ("room_class", "expected_identifier"),
    [
        (Kitchen, "kitchen_1"),
        (LivingRoom, "living_room_1"),
        (Bedroom, "bedroom_1"),
        (Bathroom, "bathroom_1"),
        (Laundryroom, "laundryroom_1"),
    ],
)
def test_rooms_use_their_class_name(
    room_class: type[Room], expected_identifier: str
) -> None:
    """
    Room identifiers derive from their semantic annotation class name.
    """
    world = World.create_with_root_body(root_body_name="root")
    room = add_room(world=world, room_class=room_class)
    named_world = NamedWorld(world=world)

    assert named_world.get_identifier(entity=room) == expected_identifier
    assert named_world.get_entity(identifier=expected_identifier) is room
    assert named_world.get_names(entity=room) == frozenset(
        {expected_identifier, expected_identifier.removesuffix("_1").replace("_", " ")}
    )


def test_room_with_room_type_uses_it() -> None:
    """
    A :class:`RoomWithWallsAndDoors` uses its explicit ``room_type`` as its name.
    """
    world = World.create_with_root_body(root_body_name="root")
    floor = add_box(
        world=world,
        item_class=Floor,
        name="gym_floor",
        center=(0.0, 0.0, -0.05),
        size=(3.0, 3.0, 0.1),
    )
    room = RoomWithWallsAndDoors(floor=floor, room_type="Home_Gym")
    with world.modify_world():
        world.add_semantic_annotation(semantic_annotation=room)
    named_world = NamedWorld(world=world)

    assert named_world.get_identifier(entity=room) == "home_gym_1"
    assert named_world.get_label(entity=room) == "home gym"


def test_two_rooms_of_one_class_stay_apart() -> None:
    """
    Two rooms of the same class receive distinct sequential identifiers and floors.
    """
    world = World.create_with_root_body(root_body_name="root")
    first = add_room(world=world, room_class=Kitchen, center_x=-2.0)
    second = add_room(world=world, room_class=Kitchen, center_x=2.0)
    named_world = NamedWorld(world=world)

    assert named_world.get_identifier(entity=first) == "kitchen_1"
    assert named_world.get_identifier(entity=second) == "kitchen_2"
    assert named_world.get_identifier(entity=first.floor) == "floor_1"
    assert named_world.get_identifier(entity=second.floor) == "floor_2"


def test_furniture_uses_body_name_with_class_categories() -> None:
    """
    Matches the unified naming scheme where ``oven_tower`` and ``cupboard`` get distinct
    body-based identifiers while both remain searchable as ``"cupboard"``.
    """
    world = create_kitchen_without_urdfs()
    named_world = NamedWorld(world=world)
    oven_tower = world.get_semantic_annotation_by_name(name="oven_tower")
    cupboard = world.get_semantic_annotation_by_name(name="cupboard")
    coffee_table = world.get_semantic_annotation_by_name(name="coffee_table")

    assert named_world.get_identifier(entity=oven_tower) == "oven_tower_1"
    assert named_world.get_identifier(entity=cupboard) == "cupboard_1"
    assert named_world.get_identifier(entity=coffee_table) == "coffee_table_1"
    assert "cupboard" in named_world.get_names(entity=oven_tower)
    assert "furniture" in named_world.get_names(entity=oven_tower)
    assert "table" in named_world.get_names(entity=coffee_table)
    assert named_world.get_entity(identifier="oven_tower_1") is oven_tower
    assert named_world.get_entity(identifier="cupboard_1") is cupboard


def test_parts_and_standalone_handles_are_not_objects() -> None:
    """
    Structural parts and handles are excluded from :attr:`NamedWorld.objects`.
    """
    world = World.create_with_root_body(root_body_name="root")
    add_room(world=world, room_class=Kitchen)
    with world.modify_world():
        drawer = add_box(
            world=world,
            item_class=Drawer,
            name="drawer",
            center=(0.0, 0.0, 0.5),
            size=(0.4, 0.4, 0.2),
        )
        handle = add_box(
            world=world,
            item_class=Handle,
            name="attached_handle",
            center=(0.25, 0.0, 0.5),
            size=(0.05, 0.02, 0.1),
        )
        drawer.add(part=handle)
        add_box(
            world=world,
            item_class=Handle,
            name="loose_handle",
            center=(1.0, 0.0, 0.5),
            size=(0.05, 0.02, 0.1),
        )
        apple = add_box(
            world=world,
            item_class=Apple,
            name="apple",
            center=(0.0, 1.0, 0.05),
            size=(0.08, 0.08, 0.08),
        )
    named_world = NamedWorld(world=world)

    assert named_world.objects == (apple,)
    assert named_world.get_identifier(entity=apple) == "apple_1"
    assert {"apple_1", "apple", NamedWorld.general_object_name}.issubset(
        named_world.get_names(entity=apple)
    )


def test_world_without_rooms_invents_no_apartment() -> None:
    """
    A world without rooms exposes no synthetic room and rejects robot room lookup.
    """
    world = World.create_with_root_body(root_body_name="root")
    add_box(
        world=world,
        item_class=Cup,
        name="cup",
        center=(0.0, 0.0, 0.1),
        size=(0.08, 0.08, 0.1),
    )
    add_robot(world=world, x=0.0)
    named_world = NamedWorld(world=world)

    assert named_world.rooms == ()
    with pytest.raises(RobotNotInAnyRoom):
        named_world.get_robot_room_identifier()


def test_live_additions_are_reflected_without_recreating_named_world() -> None:
    """
    Furniture and objects added after constructing :class:`NamedWorld` are visible
    immediately.
    """
    world = World.create_with_root_body(root_body_name="root")
    add_room(world=world, room_class=Kitchen)
    named_world = NamedWorld(world=world)
    assert named_world.furniture == ()
    assert named_world.objects == ()

    with world.modify_world():
        side_table = add_box(
            world=world,
            item_class=SideTable,
            name="side_table",
            center=(0.0, 1.0, 0.2),
            size=(0.5, 0.5, 0.4),
        )
        apple = add_box(
            world=world,
            item_class=Apple,
            name="apple",
            center=(0.0, 1.0, 0.45),
            size=(0.08, 0.08, 0.08),
        )

    assert named_world.furniture == (side_table,)
    assert named_world.objects == (apple,)
    assert named_world.get_identifier(entity=side_table) == "side_table_1"
    assert named_world.get_identifier(entity=apple) == "apple_1"


# %% capabilities and robot room lookup
@pytest.mark.parametrize(
    ("furniture_class", "expected_capabilities"),
    [
        (Table, frozenset({PlaceCapability.SUPPORTING_SURFACE})),
        (SideTable, frozenset({PlaceCapability.SUPPORTING_SURFACE})),
        (Chair, frozenset({PlaceCapability.SEAT})),
        (TrashCan, frozenset({PlaceCapability.TRASH_RECEPTACLE})),
        (Sink, frozenset()),
    ],
)
def test_capabilities_come_from_cram_mixins(
    furniture_class: type[HasRootBody],
    expected_capabilities: frozenset[PlaceCapability],
) -> None:
    """
    Place capabilities are read directly from each annotation's CRAM mixins.
    """
    world = World.create_with_root_body(root_body_name="root")
    furniture = add_box(
        world=world,
        item_class=furniture_class,
        name="item",
        center=(0.0, 0.0, 0.2),
        size=(0.4, 0.4, 0.4),
    )
    named_world = NamedWorld(world=world)

    assert named_world.get_capabilities(place=furniture) == expected_capabilities


def test_openable_capability_for_furniture_with_drawer() -> None:
    """
    Furniture owning a movable closure part advertises :attr:`PlaceCapability.OPENABLE`.
    """
    world = World.create_with_root_body(root_body_name="root")
    cupboard = add_box(
        world=world,
        item_class=Cupboard,
        name="cupboard",
        center=(0.0, 0.0, 0.5),
        size=(0.5, 0.5, 1.0),
    )
    drawer = add_box(
        world=world,
        item_class=Drawer,
        name="drawer",
        center=(0.0, 0.0, 0.3),
        size=(0.4, 0.4, 0.2),
    )
    with world.modify_world():
        drawer.mount_on_movable_joint(
            connection_specification=ScrewAxisConnectionSpecification(
                screw_axis=ScrewAxisConnection.create_prismatic_screw_axis(
                    axis=Vector3Dimensional.X()
                ),
                dof_limits=DegreeOfFreedomLimits.from_position_range_and_speed(
                    lower_position=0.0, upper_position=0.4, maximum_speed=1.0
                ),
            )
        )
        cupboard.add(part=drawer)
    named_world = NamedWorld(world=world)

    assert PlaceCapability.OPENABLE in named_world.get_capabilities(place=cupboard)


@pytest.mark.parametrize("robot_count", [0, 2])
def test_robot_room_identifier_needs_exactly_one_robot(robot_count: int) -> None:
    """
    :meth:`NamedWorld.get_robot_room_identifier` rejects worlds without a unique robot.
    """
    world = World.create_with_root_body(root_body_name="root")
    add_room(world=world, room_class=Kitchen)
    for index in range(robot_count):
        add_robot(world=world, x=float(index) * 0.2)
    named_world = NamedWorld(world=world)

    with pytest.raises(NotExactlyOneRobot):
        named_world.get_robot_room_identifier()


def test_robot_room_identifier_returns_room_or_raises_outside() -> None:
    """
    The robot resolves to the room it stands in or raises :class:`RobotNotInAnyRoom`.
    """
    world = World.create_with_root_body(root_body_name="root")
    add_room(world=world, room_class=Kitchen, center_x=-2.0)
    add_room(world=world, room_class=LivingRoom, center_x=2.0)
    add_robot(world=world, x=2.0)
    assert NamedWorld(world=world).get_robot_room_identifier() == "living_room_1"

    outside_world = World.create_with_root_body(root_body_name="root")
    add_room(world=outside_world, room_class=Kitchen, center_x=0.0)
    add_robot(world=outside_world, x=10.0)
    with pytest.raises(RobotNotInAnyRoom):
        NamedWorld(world=outside_world).get_robot_room_identifier()


# %% live EQL queries matching #149 / #148 / #164 contracts
def test_live_eql_queries_work_without_world_copy() -> None:
    """
    Runs the same style of queries used by #149 directly against live CRAM annotations
    with :class:`NamedWorld` providing names and identifiers.
    """
    world = create_kitchen_without_urdfs()
    named_world = NamedWorld(world=world)
    cupboard = world.get_semantic_annotation_by_name(name="cupboard")
    table = world.get_semantic_annotation_by_name(name="coffee_table")
    cupboard_box = cupboard.root.collision.bounding_box_collection_in_frame(
        reference_frame=world.root
    ).bounding_box()
    table_box = table.root.collision.bounding_box_collection_in_frame(
        reference_frame=world.root
    ).bounding_box()

    gripper = BodySpecification(name="gripper").spawn(world=world)
    with world.modify_world():
        world.add_semantic_annotation(
            semantic_annotation=SoftEndEffector(
                name=PrefixedName(name="gripper"), root=gripper, tool_frame=gripper
            )
        )
        hidden_apple = add_box(
            world=world,
            item_class=Apple,
            name="hidden_apple",
            center=(
                (cupboard_box.min_x + cupboard_box.max_x) / 2,
                (cupboard_box.min_y + cupboard_box.max_y) / 2,
                (cupboard_box.min_z + cupboard_box.max_z) / 2,
            ),
            size=(0.08, 0.08, 0.08),
        )
        visible_milk = add_box(
            world=world,
            item_class=Milk,
            name="visible_milk",
            center=(
                (table_box.min_x + table_box.max_x) / 2,
                (table_box.min_y + table_box.max_y) / 2,
                table_box.max_z + 0.1,
            ),
            size=(0.08, 0.08, 0.2),
        )
        held_cup = add_box(
            world=world,
            item_class=Cup,
            name="held_cup",
            center=(0.0, 0.0, 1.0),
            size=(0.08, 0.08, 0.1),
        )
    world.move_branch(branch_root=held_cup.root, new_parent=gripper)

    # 1. Place query: tables in the living room via live EQL symbolic functions
    @symbolic_function
    def item_names(*, item: HasRootBody) -> frozenset[str]:
        """
        Return lowercase matching names for ``item``.
        """
        return named_world.get_names(entity=item)

    @symbolic_function
    def room_names(*, item: HasRootBody) -> frozenset[str]:
        """
        Return lowercase matching names for the room containing ``item``.
        """
        room = find_the_room_of_an_object(item)
        return named_world.get_names(entity=room) if room is not None else frozenset()

    place_var = variable_from(named_world.furniture)
    living_room_tables = list(
        an(
            entity(place_var).where(
                and_(
                    contains(item_names(item=place_var), "table"),
                    contains(room_names(item=place_var), "living room"),
                )
            )
        ).evaluate()
    )
    desk = world.get_semantic_annotation_by_name(name="desk")
    assert set(living_room_tables) == {table, desk}

    # 2. Check live predicates directly match #149's visibility semantics
    visible_items = [
        item
        for item in named_world.objects
        if not is_annotation_held(item=item)
        and (
            (furniture := find_furniture_of_object(item=item)) is None
            or not is_inside_furniture(item=item, furniture=furniture)
            or is_open(annotation=furniture)
        )
    ]
    assert visible_items == [visible_milk]
    assert is_annotation_held(item=held_cup)
    assert is_inside_furniture(item=hidden_apple, furniture=cupboard)
    assert not is_open(annotation=cupboard)
    assert named_world.get_identifier(entity=visible_milk) == "milk_1"
    assert (
        named_world.get_identifier(entity=find_furniture_of_object(item=visible_milk))
        == "coffee_table_1"
    )
    assert isinstance(find_the_room_of_an_object(table), LivingRoom)
