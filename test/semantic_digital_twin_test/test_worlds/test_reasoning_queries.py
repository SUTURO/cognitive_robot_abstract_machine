"""
Tests of the reasoning queries over worlds and of the world reasoner.
"""

from __future__ import annotations

from dataclasses import dataclass
import os

from krrood.entity_query_language.factories import an, entity, variable_from
from semantic_digital_twin.adapters.urdf import URDFParser
from semantic_digital_twin.datastructures.soft_trunk import SoftEndEffector
from semantic_digital_twin.predefined_maps.kitchen_environment import (
    KitchenEnvironment,
)
from semantic_digital_twin.reasoning.queries import (
    annotation_class_by_label,
    closest_object_in_a_room,
    filter_annotations_by_color,
    find_furniture_of_object,
    find_objects_in_room,
    find_supporting_annotation,
    find_the_room_of_an_object,
    get_next_object_using_planar_distance,
    goal_surface_of_object,
    is_inside_furniture,
    is_open,
    semantic_annotations_on_surfaces,
    sort_annotations_by_volume,
)
from semantic_digital_twin.reasoning.robot_predicates import is_annotation_held
from semantic_digital_twin.reasoning.reasoner import CaseReasoner
from semantic_digital_twin.reasoning.world_reasoner import WorldReasoner
from semantic_digital_twin.semantic_annotations.mixins import HasRootRegion
from semantic_digital_twin.semantic_annotations.part_whole.furniture_parts import (
    HasDoors,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import *
from semantic_digital_twin.specifications.connections import (
    ScrewAxisConnectionSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import (
    FixedConnection,
    ScrewAxisConnection,
)
from semantic_digital_twin.world_description.degree_of_freedom import (
    DegreeOfFreedomLimits,
)
from semantic_digital_twin.world_description.geometry import Box
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from semantic_digital_twin.world_description.world_entity import Region
from krrood_image.color import NamedColor


def test_load_environment_returns_world():
    """
    Tests that loading the environment returns a World object with the correct root
    name.
    """
    world = KitchenEnvironment().create_world()
    assert isinstance(world, World)
    assert world.root.name == PrefixedName(name="root")


def test_load_environment_names_are_stringifiable():
    """
    Every entity name must hold a plain string local part.

    The ``create_with_new_..._in_world`` factories take the name as a string and wrap it
    into a :class:`PrefixedName` themselves. Handing them a ``PrefixedName`` nests it
    inside another one, which breaks every consumer that stringifies the name.
    """
    world = KitchenEnvironment().create_world()
    for entity in world.kinematic_structure_entities:
        assert isinstance(entity.name.name, str)
        str(entity.name)


def test_world_reasoner_reason_returns_dicts():
    """
    Reasoning over the kitchen returns a dictionary.
    """
    world = URDFParser.from_file(
        file_path="package://iai_kitchen/urdf_obj/kitchen-small.urdf"
    ).create_world()
    reasoner = WorldReasoner(world=world)

    result = reasoner.reason()

    assert isinstance(result, dict)


def test_each_reasoner_applies_rules_of_its_own():
    """
    The rules keep the last case they classified in memory for as long as they are kept,
    so they belong to the reasoner that applied them rather than to the process.
    """
    world = World()

    assert CaseReasoner(case=world).rdr is not CaseReasoner(case=world).rdr


def test_semantic_annotations_on_surfaces(kitchen_environment_fixture):
    """
    Tests that giving Table annotations gives a list of the correct annotation on top.
    """
    table1 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="fruit_table"
    )
    table2 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="vegetable_table"
    )
    table3 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="empty_table"
    )
    apple = kitchen_environment_fixture.get_semantic_annotation_by_name(name="apple")
    carrot = kitchen_environment_fixture.get_semantic_annotation_by_name(name="carrot")
    orange = kitchen_environment_fixture.get_semantic_annotation_by_name(name="orange")
    lettuce = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="lettuce"
    )
    banana1 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="banana1"
    )

    assert semantic_annotations_on_surfaces(
        [table1, table2, table3], kitchen_environment_fixture
    ) == [apple, orange, banana1, carrot, lettuce]
    assert semantic_annotations_on_surfaces([], kitchen_environment_fixture) == []


def test_get_next_object_using_planar_distance(kitchen_environment_fixture):
    """
    Tests the functionality of the `query_get_next_object_euclidean_x_y` function to
    verify that it accurately identifies the next objects based on their Euclidean
    proximity within a simulation world. The test involves setting up a virtual world,
    retrieving specific objects and annotations, and validating the results returned by
    the function against predetermined expectations.

    :raises AssertionError: If any of the function assertions fail during testing.
    """
    toya = kitchen_environment_fixture.get_body_by_name(name="base_link_body")
    table1 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="fruit_table"
    )
    table2 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="vegetable_table"
    )
    table3 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="empty_table"
    )
    apple = kitchen_environment_fixture.get_semantic_annotation_by_name(name="apple")
    carrot = kitchen_environment_fixture.get_semantic_annotation_by_name(name="carrot")
    orange = kitchen_environment_fixture.get_semantic_annotation_by_name(name="orange")
    lettuce = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="lettuce"
    )
    banana1 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="banana1"
    )

    assert get_next_object_using_planar_distance(
        toya, table1, Vector3Dimensional.Z()
    ).tolist() == [orange, banana1, apple]
    assert get_next_object_using_planar_distance(
        toya, table2, Vector3Dimensional.Z()
    ).tolist() == [
        carrot,
        lettuce,
    ]
    assert get_next_object_using_planar_distance(
        apple.bodies[0], table1, Vector3Dimensional.Z()
    ).tolist() == [apple, banana1, orange]
    assert get_next_object_using_planar_distance(
        apple.bodies[0], table1, Vector3Dimensional.Y()
    ).tolist() == [apple, orange, banana1]

    assert (
        get_next_object_using_planar_distance(
            toya, table3, Vector3Dimensional.Z()
        ).tolist()
        == []
    )


def test_goal_surface_of_object(kitchen_environment_fixture):
    """
    Tests the `goal_surface_of_object` function for determining the surface of the most
    suitable semantic annotation object from a set of candidates based on similarity and
    other constraints.

    The function is evaluated under multiple scenarios to verify its logic in choosing
    the correct table, handling empty tables, and cases with no valid candidates.
    """
    table1 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="fruit_table"
    )
    table2 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="vegetable_table"
    )
    table3 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="empty_table"
    )
    table4 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="empty_table2"
    )

    banana = kitchen_environment_fixture.get_semantic_annotation_by_name(name="banana")
    apple = kitchen_environment_fixture.get_semantic_annotation_by_name(name="apple")
    carrot = kitchen_environment_fixture.get_semantic_annotation_by_name(name="carrot")
    orange = kitchen_environment_fixture.get_semantic_annotation_by_name(name="orange")
    lettuce = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="lettuce"
    )

    # choosing the correct table
    assert goal_surface_of_object(banana, [table1, table2, table3]) == table1
    assert goal_surface_of_object(carrot, [table1, table2, table3]) == table2
    # choosing the empty table
    assert goal_surface_of_object(lettuce, [table1, table3]) == table3
    assert goal_surface_of_object(table1, [table1, table2, table3]) == table3
    # trying with a new threshold
    assert goal_surface_of_object(orange, [table2, table3], 3) == table2
    # returning None if there is no empty table or no tables
    assert goal_surface_of_object(apple, [table2]) == None
    assert goal_surface_of_object(orange, []) == None
    # trying with 2 empty tables
    assert goal_surface_of_object(apple, [table2, table3, table4]) == table3
    assert goal_surface_of_object(apple, [table2, table4, table3]) == table4


def test_filter_annotations_by_color(kitchen_environment_fixture):
    """
    Tests the filter_annotations_by_color function by verifying the retrieval of
    semantic annotations by their associated colors.

    The function validates that calling filter_annotations_by_color with different color
    parameters returns the expected list of annotations corresponding to that color
    within the given list of objects.
    """
    table1 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="fruit_table"
    )
    table2 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="vegetable_table"
    )
    apple = kitchen_environment_fixture.get_semantic_annotation_by_name(name="apple")
    orange = kitchen_environment_fixture.get_semantic_annotation_by_name(name="orange")
    carrot = kitchen_environment_fixture.get_semantic_annotation_by_name(name="carrot")

    assert filter_annotations_by_color(
        NamedColor.RED.color, [apple, orange]
    ).tolist() == [apple]
    assert filter_annotations_by_color(
        NamedColor.ORANGE.color, [apple, orange]
    ).tolist() == [orange]
    assert (
        filter_annotations_by_color(
            NamedColor.BLUE.color, [apple, orange, carrot]
        ).tolist()
        == []
    )
    assert filter_annotations_by_color(
        NamedColor.ORANGE.color,
        (
            semantic_annotations_on_surfaces(
                [table1, table2], kitchen_environment_fixture
            )
        ),
    ).tolist() == [orange, carrot]
    assert filter_annotations_by_color(NamedColor.YELLOW.color, []).tolist() == []


def test_annotation_class_by_label():
    """
    Tests the annotation_class_by_label function by verifying the retrieval of the
    semantic class.
    """
    assert annotation_class_by_label("candy_autodrop_box_cadillacs") == Candy
    assert annotation_class_by_label("milk_jumbo_pack_voll") == Milk
    assert annotation_class_by_label("bowl_collapsable_yellowgrey") == Bowl

    assert annotation_class_by_label("unknown_object") is None


def test_sort_annotations_by_volume(kitchen_environment_fixture):
    """
    Tests the sort_annotations_by_volume function by verifying the order of the returned
    annotations.
    """
    table1 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="fruit_table"
    )
    table2 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="vegetable_table"
    )

    apple = kitchen_environment_fixture.get_semantic_annotation_by_name(name="apple")
    carrot = kitchen_environment_fixture.get_semantic_annotation_by_name(name="carrot")
    lettuce = kitchen_environment_fixture.get_semantic_annotation_by_name(
        name="lettuce"
    )

    assert sort_annotations_by_volume([]) == []
    assert sort_annotations_by_volume([apple, carrot]) == [apple, carrot]
    assert sort_annotations_by_volume([table1, lettuce, apple]) == [
        table1,
        lettuce,
        apple,
    ]
    assert sort_annotations_by_volume([table1, lettuce, apple], False) == [
        apple,
        lettuce,
        table1,
    ]
    assert sort_annotations_by_volume(
        semantic_annotations_on_surfaces([table2], kitchen_environment_fixture)
    ) == [lettuce, carrot]


def test_world_reasoner_leaves_urdf_doors_and_drawers_on_their_own_joints():
    """
    Doors and drawers loaded from a URDF hang straight from their cabinet on an active
    connection, e.g. ``iai_fridge_main`` -> ``iai_fridge_door`` in ``kitchen-
    small.urdf``.

    Recognising them must not change the kinematic structure: each one's joint is that
    connection.
    """
    world = URDFParser.from_file(
        file_path="package://iai_kitchen/urdf_obj/kitchen-small.urdf"
    ).create_world()
    connections_before_reasoning = set(world.connections)
    reasoner = WorldReasoner(world=world)

    reasoner.infer_semantic_annotations()

    assert set(world.connections) == connections_before_reasoning
    doors = world.get_semantic_annotations_by_type(semantic_annotation_type=Door)
    assert doors
    for door in doors:
        assert door.movable_joint.behaves_like_a_revolute_connection
    drawers = world.get_semantic_annotations_by_type(semantic_annotation_type=Drawer)
    assert drawers
    for drawer in drawers:
        assert drawer.movable_joint.behaves_like_a_prismatic_connection


def test_find_objects_in_room():
    """
    Tests the `find_objects_in_room` function by verifying that it correctly identifies.
    """
    world = KitchenEnvironment().create_world()
    [sofa] = world.get_semantic_annotations_by_type(semantic_annotation_type=Sofa)
    assert find_objects_in_room(
        object_type=Sofa, room_type=LivingRoom, world=world
    ) == [sofa]
    assert find_objects_in_room(object_type=Sofa, room_type=Kitchen, world=world) == []


def test_find_the_room_of_an_object():
    """
    Tests the `find_the_room_of_an_object` function by verifying that it correctly
    identifies.
    """
    world = KitchenEnvironment().create_world()
    sofa = world.get_semantic_annotations_by_type(semantic_annotation_type=Sofa)[0]
    living_room = world.get_semantic_annotations_by_type(
        semantic_annotation_type=LivingRoom
    )[0]

    assert find_the_room_of_an_object(sofa) == living_room

    with world.modify_world():
        random_object = Milk.create_with_new_body_in_world(
            name="random_object",
            world=world,
            world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=-10.0, y=-10.0
            ),
        )

    assert find_the_room_of_an_object(random_object) is None


def test_closest_object_in_a_room():
    """
    Tests the `closest_object_in_a_room` function by verifying that it correctly identifies.
    """
    world = KitchenEnvironment().create_world()
    toya = world.get_body_by_name(name="trash_can")
    cooking_table = world.get_semantic_annotation_by_name(name="cooking_table")
    dining_table = world.get_semantic_annotation_by_name(name="dining_table")
    desk = world.get_semantic_annotation_by_name(name="desk")
    coffee_table = world.get_semantic_annotation_by_name(name="coffee_table")

    assert closest_object_in_a_room(toya, Table, room_type=LivingRoom).tolist() == [
        desk,
        coffee_table,
    ]
    assert closest_object_in_a_room(toya, Table).tolist() == [
        cooking_table,
        dining_table,
        desk,
        coffee_table,
    ]


# %% furniture, support, containment, opening state and held checks
def _spawn_test_box(
    *,
    world: World,
    item_class: type[HasRootBody],
    name: str,
    center: tuple[float, float, float],
    size: tuple[float, float, float],
) -> HasRootBody:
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


def _create_kitchen_without_urdfs() -> World:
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


def _create_table_room_world() -> tuple[World, Floor, Table]:
    """
    Create a kitchen room with a floor and a centered table.
    """
    world = World.create_with_root_body(root_body_name="root")
    with world.modify_world():
        floor = _spawn_test_box(
            world=world,
            item_class=Floor,
            name="floor",
            center=(0.0, 0.0, -0.05),
            size=(4.0, 4.0, 0.1),
        )
        world.add_semantic_annotation(semantic_annotation=Kitchen(floor=floor))
        table = _spawn_test_box(
            world=world,
            item_class=Table,
            name="table",
            center=(0.0, 0.0, 0.4),
            size=(1.0, 1.0, 0.8),
        )
    return world, floor, table


def test_find_supporting_annotation_handles_surface_overhang_float_and_stack() -> None:
    """
    Direct support prefers touching bodies (including overhangs, cooktops, floors and
    stacks) and falls back to a downward ray for floating detections.
    """
    world, floor, table = _create_table_room_world()
    with world.modify_world():
        touching = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="touching",
            center=(0.0, 0.0, 0.85),
            size=(0.1, 0.1, 0.1),
        )
        overhang = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="overhang",
            center=(0.52, 0.0, 0.85),
            size=(0.2, 0.1, 0.1),
        )
        floating = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="floating",
            center=(-0.2, 0.0, 0.86),
            size=(0.1, 0.1, 0.1),
        )
        bowl = _spawn_test_box(
            world=world,
            item_class=Bowl,
            name="bowl",
            center=(0.0, 0.3, 0.85),
            size=(0.2, 0.2, 0.1),
        )
        stacked = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="stacked",
            center=(0.0, 0.3, 0.95),
            size=(0.1, 0.1, 0.1),
        )
        cooktop = _spawn_test_box(
            world=world,
            item_class=Cooktop,
            name="cooktop",
            center=(0.2, -0.25, 0.81),
            size=(0.3, 0.3, 0.02),
        )
        on_cooktop = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="on_cooktop",
            center=(0.2, -0.25, 0.87),
            size=(0.1, 0.1, 0.1),
        )
        on_floor = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="on_floor",
            center=(1.2, 0.0, 0.05),
            size=(0.1, 0.1, 0.1),
        )

    assert find_supporting_annotation(item=touching) is table
    assert find_supporting_annotation(item=overhang) is table
    assert find_supporting_annotation(item=floating) is table
    assert find_supporting_annotation(item=stacked) is bowl
    assert find_supporting_annotation(item=on_cooktop) is cooktop
    assert find_supporting_annotation(item=on_floor) is floor


def test_find_furniture_of_object_covers_support_attachment_and_updates() -> None:
    """
    Objects resolve to their attached furniture, else trace through objects and loose
    parts down to furniture or ``None`` for floors, reflecting new furniture live.
    """
    world, _, table = _create_table_room_world()
    with world.modify_world():
        touching = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="touching",
            center=(0.0, 0.0, 0.85),
            size=(0.1, 0.1, 0.1),
        )
        floating = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="floating",
            center=(-0.2, 0.0, 0.86),
            size=(0.1, 0.1, 0.1),
        )
        sunk = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="sunk",
            center=(-0.3, -0.2, 0.84),
            size=(0.1, 0.1, 0.1),
        )
        overhang = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="overhang",
            center=(0.52, 0.0, 0.85),
            size=(0.2, 0.1, 0.1),
        )
        _spawn_test_box(
            world=world,
            item_class=Bowl,
            name="bowl",
            center=(0.0, 0.3, 0.85),
            size=(0.2, 0.2, 0.1),
        )
        stacked = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="stacked",
            center=(0.0, 0.3, 0.95),
            size=(0.1, 0.1, 0.1),
        )
        _spawn_test_box(
            world=world,
            item_class=Cooktop,
            name="cooktop",
            center=(0.2, -0.25, 0.81),
            size=(0.3, 0.3, 0.02),
        )
        on_cooktop = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="on_cooktop",
            center=(0.2, -0.25, 0.87),
            size=(0.1, 0.1, 0.1),
        )
        on_floor = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="on_floor",
            center=(1.2, 0.0, 0.05),
            size=(0.1, 0.1, 0.1),
        )
        attached = _spawn_test_box(
            world=world,
            item_class=Milk,
            name="attached",
            center=(1.2, 1.0, 0.5),
            size=(0.08, 0.08, 0.2),
        )
    world.move_branch(branch_root=attached.root, new_parent=table.root)

    assert find_furniture_of_object(item=touching) is table
    assert find_furniture_of_object(item=floating) is table
    assert find_furniture_of_object(item=sunk) is table
    assert find_furniture_of_object(item=overhang) is table
    assert find_furniture_of_object(item=stacked) is table
    assert find_furniture_of_object(item=on_cooktop) is table
    assert find_furniture_of_object(item=on_floor) is None
    assert find_furniture_of_object(item=attached) is table

    with world.modify_world():
        side_table = _spawn_test_box(
            world=world,
            item_class=SideTable,
            name="side_table",
            center=(-1.2, 0.0, 0.0),
            size=(0.4, 0.4, 0.04),
        )
        on_new = _spawn_test_box(
            world=world,
            item_class=Cup,
            name="on_new",
            center=(-1.2, 0.0, 0.07),
            size=(0.08, 0.08, 0.1),
        )
    assert find_furniture_of_object(item=on_new) is side_table


def test_multibody_object_with_child_collision_geometry() -> None:
    """
    A graspable object whose collision geometry sits on a child body below its root is
    still detected by both :func:`find_furniture_of_object` and
    :func:`is_inside_furniture`.
    """
    world, _, table = _create_table_room_world()
    with world.modify_world():
        cupboard = _spawn_test_box(
            world=world,
            item_class=Cupboard,
            name="cupboard",
            center=(-1.2, 0.0, 0.5),
            size=(0.6, 0.6, 1.0),
        )
        milk_root = Body(name=PrefixedName(name="milk_root"))
        milk_body = Body(
            name=PrefixedName(name="milk_body"),
            collision=ShapeCollection(shapes=[Box(scale=Scale(x=0.08, y=0.08, z=0.2))]),
        )
        world.add_connection(
            connection=FixedConnection(
                parent=world.root,
                child=milk_root,
                parent_T_connection_expression=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    x=0.0, y=0.0, z=1.5, reference_frame=world.root
                ),
            )
        )
        world.add_connection(
            connection=FixedConnection(
                parent=milk_root,
                child=milk_body,
                parent_T_connection_expression=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    x=0.0, y=0.0, z=-0.6, reference_frame=milk_root
                ),
            )
        )
        milk = Milk(root=milk_root)
        world.add_semantic_annotation(semantic_annotation=milk)

        enclosed_root = Body(name=PrefixedName(name="enclosed_root"))
        enclosed_body = Body(
            name=PrefixedName(name="enclosed_body"),
            collision=ShapeCollection(shapes=[Box(scale=Scale(x=0.08, y=0.08, z=0.1))]),
        )
        world.add_connection(
            connection=FixedConnection(
                parent=world.root,
                child=enclosed_root,
                parent_T_connection_expression=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    x=-1.2, y=0.0, z=1.5, reference_frame=world.root
                ),
            )
        )
        world.add_connection(
            connection=FixedConnection(
                parent=enclosed_root,
                child=enclosed_body,
                parent_T_connection_expression=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    x=0.0, y=0.0, z=-1.0, reference_frame=enclosed_root
                ),
            )
        )
        enclosed_cup = Cup(root=enclosed_root)
        world.add_semantic_annotation(semantic_annotation=enclosed_cup)

    assert find_furniture_of_object(item=milk) is table
    assert is_inside_furniture(item=enclosed_cup, furniture=cupboard)


def test_is_inside_and_standalone_boundaries_in_kitchen() -> None:
    """
    Containment excludes sunk objects on top surfaces, supports custom thresholds, and
    keeps standalone furniture like the oven separate from the oven tower.
    """
    world = _create_kitchen_without_urdfs()
    cupboard = world.get_semantic_annotation_by_name(name="cupboard")
    oven_tower = world.get_semantic_annotation_by_name(name="oven_tower")
    oven = world.get_semantic_annotation_by_name(name="oven")
    island = world.get_semantic_annotation_by_name(name="kitchen_island")
    drawer = world.get_semantic_annotation_by_name(name="sideboard_drawer_0_0")
    cupboard_box = cupboard.root.collision.bounding_box_collection_in_frame(
        reference_frame=world.root
    ).bounding_box()
    oven_box = oven.root.collision.bounding_box_collection_in_frame(
        reference_frame=world.root
    ).bounding_box()
    drawer_box = drawer.root.collision.bounding_box_collection_in_frame(
        reference_frame=world.root
    ).bounding_box()

    with world.modify_world():
        inside_cupboard = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="inside_cupboard",
            center=(
                (cupboard_box.min_x + cupboard_box.max_x) / 2,
                (cupboard_box.min_y + cupboard_box.max_y) / 2,
                (cupboard_box.min_z + cupboard_box.max_z) / 2,
            ),
            size=(0.08, 0.08, 0.08),
        )
        on_top = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="on_top",
            center=(
                (cupboard_box.min_x + cupboard_box.max_x) / 2,
                (cupboard_box.min_y + cupboard_box.max_y) / 2,
                cupboard_box.max_z + 0.04,
            ),
            size=(0.08, 0.08, 0.08),
        )
        sunk_plate = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="sunk_plate",
            center=(
                (cupboard_box.min_x + cupboard_box.max_x) / 2,
                (cupboard_box.min_y + cupboard_box.max_y) / 2,
                cupboard_box.max_z,
            ),
            size=(0.2, 0.2, 0.02),
        )
        in_oven = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="in_oven",
            center=(
                (oven_box.min_x + oven_box.max_x) / 2,
                (oven_box.min_y + oven_box.max_y) / 2,
                (oven_box.min_z + oven_box.max_z) / 2,
            ),
            size=(0.08, 0.08, 0.08),
        )
        in_drawer = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="in_drawer",
            center=(
                (drawer_box.min_x + drawer_box.max_x) / 2,
                (drawer_box.min_y + drawer_box.max_y) / 2,
                (drawer_box.min_z + drawer_box.max_z) / 2,
            ),
            size=(0.08, 0.08, 0.08),
        )
    world.move_branch(branch_root=in_oven.root, new_parent=oven.root)

    assert is_inside_furniture(item=inside_cupboard, furniture=cupboard)
    assert not is_inside_furniture(item=on_top, furniture=cupboard)
    assert not is_inside_furniture(item=sunk_plate, furniture=cupboard)
    assert is_inside_furniture(
        item=sunk_plate, furniture=cupboard, minimum_containment_ratio=0.4
    )
    assert find_furniture_of_object(item=in_oven) is oven
    assert find_furniture_of_object(item=in_oven) is not oven_tower
    assert is_inside_furniture(item=in_oven, furniture=oven)
    assert not is_inside_furniture(item=in_oven, furniture=cupboard)
    assert find_furniture_of_object(item=in_drawer) is island
    assert is_inside_furniture(item=in_drawer, furniture=island)


def test_is_open_covers_limits_directions_thresholds_and_furniture() -> None:
    """
    :func:`is_open` handles positive and negative joint travel, threshold boundaries,
    missing or equal limits, unmounted closures and furniture with nested parts.
    """
    world = _create_kitchen_without_urdfs()
    cupboard = world.get_semantic_annotation_by_name(name="cupboard")
    assert not is_open(annotation=cupboard)
    cupboard_door = cupboard.doors[1]
    lower_limit = cupboard_door.movable_joint.dof.limits.lower.position
    cupboard_door.movable_joint.position = lower_limit * 0.89
    assert not is_open(annotation=cupboard_door)
    assert is_open(annotation=cupboard_door, minimum_opening_ratio=0.8)
    cupboard_door.movable_joint.position = lower_limit * 0.9
    assert is_open(annotation=cupboard_door)
    assert is_open(annotation=cupboard)

    island = world.get_semantic_annotation_by_name(name="kitchen_island")
    assert not is_open(annotation=island)
    drawer = world.get_semantic_annotation_by_name(name="sideboard_drawer_0_0")
    drawer.movable_joint.position = drawer.movable_joint.dof.limits.upper.position
    assert is_open(annotation=drawer)
    assert is_open(annotation=island)

    synthetic = World.create_with_root_body(root_body_name="root")
    with synthetic.modify_world():
        unmounted = _spawn_test_box(
            world=synthetic,
            item_class=Drawer,
            name="unmounted_drawer",
            center=(0.0, 0.0, 0.5),
            size=(0.3, 0.3, 0.1),
        )
        unlimited = _spawn_test_box(
            world=synthetic,
            item_class=Drawer,
            name="unlimited_drawer",
            center=(1.0, 0.0, 0.5),
            size=(0.3, 0.3, 0.1),
        )
        equal_limits = _spawn_test_box(
            world=synthetic,
            item_class=Drawer,
            name="equal_drawer",
            center=(2.0, 0.0, 0.5),
            size=(0.3, 0.3, 0.1),
        )
        unlimited.mount_on_movable_joint(
            connection_specification=ScrewAxisConnectionSpecification(
                screw_axis=ScrewAxisConnection.create_prismatic_screw_axis(
                    axis=Vector3Dimensional.X()
                ),
                dof_limits=DegreeOfFreedomLimits.from_position_range_and_speed(
                    lower_position=None, upper_position=None, maximum_speed=1.0
                ),
            )
        )
        equal_limits.mount_on_movable_joint(
            connection_specification=ScrewAxisConnectionSpecification(
                screw_axis=ScrewAxisConnection.create_prismatic_screw_axis(
                    axis=Vector3Dimensional.X()
                ),
                dof_limits=DegreeOfFreedomLimits.from_position_range_and_speed(
                    lower_position=0.0, upper_position=0.0, maximum_speed=1.0
                ),
            )
        )
    assert not is_open(annotation=unmounted)
    assert not is_open(annotation=unlimited)
    assert not is_open(annotation=equal_limits)


def test_is_open_supports_has_parts_without_has_root_body() -> None:
    """
    :func:`is_open` works on a :class:`HasParts` annotation whose root is a
    :class:`Region` rather than a :class:`Body`.
    """

    @dataclass(eq=False, kw_only=True)
    class RegionWithDoors(HasDoors, HasRootRegion):
        """
        Mimic annotation with a region root holding doors.
        """

    world = World.create_with_root_body(root_body_name="root")
    region = Region(name=PrefixedName(name="doorway_region"))
    with world.modify_world():
        world.add_connection(
            connection=FixedConnection(parent=world.root, child=region)
        )
        door = _spawn_test_box(
            world=world,
            item_class=Door,
            name="region_door",
            center=(0.0, 0.0, 1.0),
            size=(0.05, 0.8, 2.0),
        )
        handle = _spawn_test_box(
            world=world,
            item_class=Handle,
            name="region_door_handle",
            center=(0.05, 0.3, 1.0),
            size=(0.05, 0.02, 0.1),
        )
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
        region_with_doors = RegionWithDoors(root=region, doors=[door])
        world.add_semantic_annotation(semantic_annotation=region_with_doors)

    assert not is_open(annotation=region_with_doors)
    door.movable_joint.position = door.movable_joint.dof.limits.upper.position
    assert is_open(annotation=region_with_doors)


def test_is_annotation_held_includes_stacked_objects_on_held_support() -> None:
    """
    A grasped bowl and a two-level stack of objects resting on it all count as held.
    """
    world, _, table = _create_table_room_world()
    gripper = BodySpecification(name="gripper").spawn(world=world)
    with world.modify_world():
        world.add_semantic_annotation(
            semantic_annotation=SoftEndEffector(
                name=PrefixedName(name="gripper"), root=gripper, tool_frame=gripper
            )
        )
        bowl = _spawn_test_box(
            world=world,
            item_class=Bowl,
            name="bowl",
            center=(0.0, 0.0, 1.0),
            size=(0.3, 0.3, 0.02),
        )
        apple_on_bowl = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="apple_on_bowl",
            center=(0.0, 0.0, 1.04),
            size=(0.06, 0.06, 0.06),
        )
        banana_on_apple = _spawn_test_box(
            world=world,
            item_class=Banana,
            name="banana_on_apple",
            center=(0.0, 0.0, 1.09),
            size=(0.04, 0.04, 0.04),
        )
        on_table = _spawn_test_box(
            world=world,
            item_class=Cup,
            name="on_table",
            center=(0.0, 0.0, 0.85),
            size=(0.08, 0.08, 0.1),
        )
    world.move_branch(branch_root=bowl.root, new_parent=gripper)

    assert is_annotation_held(item=bowl)
    assert is_annotation_held(item=apple_on_bowl)
    assert is_annotation_held(item=banana_on_apple)
    assert find_furniture_of_object(item=bowl) is None
    assert find_furniture_of_object(item=apple_on_bowl) is None
    assert not is_annotation_held(item=on_table)
    assert find_furniture_of_object(item=on_table) is table


def test_reasoning_queries_compose_in_eql() -> None:
    """
    The new symbolic functions compose directly inside EQL ``where`` clauses.
    """
    world = _create_kitchen_without_urdfs()
    cupboard = world.get_semantic_annotation_by_name(name="cupboard")
    drawer = world.get_semantic_annotation_by_name(name="sideboard_drawer_0_0")
    drawer.movable_joint.position = drawer.movable_joint.dof.limits.upper.position
    cupboard_box = cupboard.root.collision.bounding_box_collection_in_frame(
        reference_frame=world.root
    ).bounding_box()
    with world.modify_world():
        apple = _spawn_test_box(
            world=world,
            item_class=Apple,
            name="apple",
            center=(
                (cupboard_box.min_x + cupboard_box.max_x) / 2,
                (cupboard_box.min_y + cupboard_box.max_y) / 2,
                (cupboard_box.min_z + cupboard_box.max_z) / 2,
            ),
            size=(0.08, 0.08, 0.08),
        )
        table = world.get_semantic_annotation_by_name(name="dining_table")
        table_box = table.root.collision.bounding_box_collection_in_frame(
            reference_frame=world.root
        ).bounding_box()
        cup = _spawn_test_box(
            world=world,
            item_class=Cup,
            name="cup",
            center=(
                (table_box.min_x + table_box.max_x) / 2,
                (table_box.min_y + table_box.max_y) / 2,
                table_box.max_z + 0.05,
            ),
            size=(0.08, 0.08, 0.1),
        )

    island = world.get_semantic_annotation_by_name(name="kitchen_island")
    furniture_var = variable_from([cupboard, island])
    assert list(
        an(entity(furniture_var).where(is_open(annotation=furniture_var))).evaluate()
    ) == [island]

    item_var = variable_from([apple, cup])
    assert list(
        an(
            entity(item_var).where(
                is_inside_furniture(item=item_var, furniture=cupboard)
            )
        ).evaluate()
    ) == [apple]
    assert list(
        an(
            entity(item_var).where(find_furniture_of_object(item=item_var) == table)
        ).evaluate()
    ) == [cup]
    assert (
        list(an(entity(item_var).where(is_annotation_held(item=item_var))).evaluate())
        == []
    )
