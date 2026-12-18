"""
The queries over the semantic annotations of a world.
"""

from __future__ import annotations

import os

import numpy as np
import pytest
from krrood_spatial_math.spatial_types import Point2

from semantic_digital_twin.adapters.urdf import URDFParser
from semantic_digital_twin.predefined_maps.kitchen_environment import (
    KitchenEnvironment,
)
from semantic_digital_twin.reasoning.queries import (
    semantic_annotations_on_surfaces,
    get_next_object_using_planar_distance,
    goal_surface_of_object,
    filter_annotations_by_color,
    annotation_class_by_label,
    sort_annotations_by_volume,
    find_objects_in_room,
    find_the_room_of_an_object, closest_object_in_a_room,
    drive_to_free_space,
    drive_to_free_spaces,
)
from semantic_digital_twin.reasoning.reasoner import CaseReasoner
from semantic_digital_twin.reasoning.world_reasoner import WorldReasoner
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.semantic_annotations.semantic_annotations import *
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import (
    PrismaticConnection,
    RevoluteConnection,
)
from semantic_digital_twin.world_description.geometry import (
    Color,
    VolumetricBoundingBox,
)


def test_load_environment_returns_world():
    """
    Tests that loading the environment returns a World object with the correct root
    name.
    """
    world = KitchenEnvironment().create_world()
    assert isinstance(world, World)
    assert world.root.name == PrefixedName("root")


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
    urdf_dir = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "..",
        "..",
        "..",
        "semantic_digital_twin",
        "resources",
        "urdf",
    )
    world = URDFParser.from_file(
        file_path=os.path.join(urdf_dir, "kitchen-small.urdf")
    ).create_world()
    reasoner = WorldReasoner(world)

    result = reasoner.reason()

    assert isinstance(result, dict)


def test_each_reasoner_applies_rules_of_its_own():
    """
    The rules keep the last case they classified in memory for as long as they are kept,
    so they belong to the reasoner that applied them rather than to the process.
    """
    world = World()

    assert CaseReasoner(world).rdr is not CaseReasoner(world).rdr


def test_semantic_annotations_on_surfaces(kitchen_environment_fixture):
    """
    Tests that giving Table annotations gives a list of the correct annotation on top.
    """
    table1 = kitchen_environment_fixture.get_semantic_annotation_by_name("fruit_table")
    table2 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        "vegetable_table"
    )
    table3 = kitchen_environment_fixture.get_semantic_annotation_by_name("empty_table")
    apple = kitchen_environment_fixture.get_semantic_annotation_by_name("apple")
    carrot = kitchen_environment_fixture.get_semantic_annotation_by_name("carrot")
    orange = kitchen_environment_fixture.get_semantic_annotation_by_name("orange")
    lettuce = kitchen_environment_fixture.get_semantic_annotation_by_name("lettuce")
    banana1 = kitchen_environment_fixture.get_semantic_annotation_by_name("banana1")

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
    toya = kitchen_environment_fixture.get_body_by_name("base_link_body")
    table1 = kitchen_environment_fixture.get_semantic_annotation_by_name("fruit_table")
    table2 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        "vegetable_table"
    )
    table3 = kitchen_environment_fixture.get_semantic_annotation_by_name("empty_table")
    apple = kitchen_environment_fixture.get_semantic_annotation_by_name("apple")
    carrot = kitchen_environment_fixture.get_semantic_annotation_by_name("carrot")
    orange = kitchen_environment_fixture.get_semantic_annotation_by_name("orange")
    lettuce = kitchen_environment_fixture.get_semantic_annotation_by_name("lettuce")
    banana1 = kitchen_environment_fixture.get_semantic_annotation_by_name("banana1")

    assert get_next_object_using_planar_distance(
        toya, table1, Vector3.Z()
    ).tolist() == [orange, banana1, apple]
    assert get_next_object_using_planar_distance(
        toya, table2, Vector3.Z()
    ).tolist() == [
        carrot,
        lettuce,
    ]
    assert get_next_object_using_planar_distance(
        apple.bodies[0], table1, Vector3.Z()
    ).tolist() == [apple, banana1, orange]
    assert get_next_object_using_planar_distance(
        apple.bodies[0], table1, Vector3.Y()
    ).tolist() == [apple, orange, banana1]

    assert (
        get_next_object_using_planar_distance(toya, table3, Vector3.Z()).tolist() == []
    )


def test_goal_surface_of_object(kitchen_environment_fixture):
    """
    Tests the `goal_surface_of_object` function for determining the surface of the most
    suitable semantic annotation object from a set of candidates based on similarity and
    other constraints.

    The function is evaluated under multiple scenarios to verify its logic in choosing
    the correct table, handling empty tables, and cases with no valid candidates.
    """
    table1 = kitchen_environment_fixture.get_semantic_annotation_by_name("fruit_table")
    table2 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        "vegetable_table"
    )
    table3 = kitchen_environment_fixture.get_semantic_annotation_by_name("empty_table")
    table4 = kitchen_environment_fixture.get_semantic_annotation_by_name("empty_table2")

    banana = kitchen_environment_fixture.get_semantic_annotation_by_name("banana")
    apple = kitchen_environment_fixture.get_semantic_annotation_by_name("apple")
    carrot = kitchen_environment_fixture.get_semantic_annotation_by_name("carrot")
    orange = kitchen_environment_fixture.get_semantic_annotation_by_name("orange")
    lettuce = kitchen_environment_fixture.get_semantic_annotation_by_name("lettuce")

    # choosing the correct table
    assert goal_surface_of_object(banana, [table1, table2, table3]) == table1
    assert goal_surface_of_object(carrot, [table1, table2, table3]) == table2
    # choosing the empty table
    assert goal_surface_of_object(lettuce, [table1, table3]) == table3
    assert goal_surface_of_object(table1, [table1, table2, table3]) == table3
    # trying with a new threshold
    assert goal_surface_of_object(orange, [table2, table3], 2) == table2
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
    table1 = kitchen_environment_fixture.get_semantic_annotation_by_name("fruit_table")
    table2 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        "vegetable_table"
    )
    apple = kitchen_environment_fixture.get_semantic_annotation_by_name("apple")
    orange = kitchen_environment_fixture.get_semantic_annotation_by_name("orange")
    carrot = kitchen_environment_fixture.get_semantic_annotation_by_name("carrot")

    assert filter_annotations_by_color(Color.RED(), [apple, orange]).tolist() == [apple]
    assert filter_annotations_by_color(Color.ORANGE(), [apple, orange]).tolist() == [
        orange
    ]
    assert (
        filter_annotations_by_color(Color.BLUE(), [apple, orange, carrot]).tolist()
        == []
    )
    assert filter_annotations_by_color(
        Color.ORANGE(),
        (
            semantic_annotations_on_surfaces(
                [table1, table2], kitchen_environment_fixture
            )
        ),
    ).tolist() == [orange, carrot]
    assert filter_annotations_by_color(Color.YELLOW(), []).tolist() == []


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
    table1 = kitchen_environment_fixture.get_semantic_annotation_by_name("fruit_table")
    table2 = kitchen_environment_fixture.get_semantic_annotation_by_name(
        "vegetable_table"
    )

    apple = kitchen_environment_fixture.get_semantic_annotation_by_name("apple")
    carrot = kitchen_environment_fixture.get_semantic_annotation_by_name("carrot")
    lettuce = kitchen_environment_fixture.get_semantic_annotation_by_name("lettuce")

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
    connection, e.g. ``iai_fridge_main`` -> (revolute) -> ``iai_fridge_door`` in
    ``coraplex``'s ``kitchen-small.urdf``.

    Recognising them must not change the
    kinematic structure: each one's joint is that connection.
    """
    coraplex_worlds_directory = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "..",
        "..",
        "..",
        "coraplex",
        "resources",
        "worlds",
    )
    world = URDFParser.from_file(
        file_path=os.path.join(coraplex_worlds_directory, "kitchen-small.urdf")
    ).create_world()
    connections_before_reasoning = set(world.connections)
    reasoner = WorldReasoner(world)

    reasoner.infer_semantic_annotations()

    assert set(world.connections) == connections_before_reasoning
    doors = world.get_semantic_annotations_by_type(Door)
    assert doors
    for door in doors:
        assert isinstance(door.movable_joint, RevoluteConnection)
    drawers = world.get_semantic_annotations_by_type(Drawer)
    assert drawers
    for drawer in drawers:
        assert isinstance(drawer.movable_joint, PrismaticConnection)


def test_find_objects_in_room():
    """
    Tests the `find_objects_in_room` function by verifying that it correctly identifies.
    """
    world = KitchenEnvironment().create_world()
    [sofa] = world.get_semantic_annotations_by_type(Sofa)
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
    sofa = world.get_semantic_annotations_by_type(Sofa)[0]
    living_room = world.get_semantic_annotations_by_type(LivingRoom)[0]

    assert find_the_room_of_an_object(sofa) == living_room

    with world.modify_world():
        random_object = Milk.create_with_new_body_in_world(
            name="random_object",
            world=world,
            world_root_T_self=HomogeneousTransformationMatrix.from_xyz_rpy(
                x=-10.0, y=-10.0
            ),
        )

    assert find_the_room_of_an_object(random_object) is None

def test_closest_object_in_a_room():
    """
    Tests the `closest_object_in_a_room` function by verifying that it correctly
    identifies.
    """
    world = KitchenEnvironment().create_world()
    toya = world.get_body_by_name("trash_can")
    cooking_table = world.get_semantic_annotation_by_name("cooking_table")
    dining_table = world.get_semantic_annotation_by_name("dining_table")
    desk = world.get_semantic_annotation_by_name("desk")
    coffee_table = world.get_semantic_annotation_by_name("coffee_table")

    expected_names = [
        "desk",
        "sideboard",
        "counter_top",
        "coffee_table",
        "cooking_table",
        "dining_table",
    ]
    ordered = closest_object_in_a_room(desk.root, (Table, CounterTop)).tolist()

    # print(closest_object_in_a_room(toya, Table, room_type=LivingRoom).tolist())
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
    assert ordered == [
        world.get_semantic_annotation_by_name(name) for name in expected_names
    ]


# %% driving to the free space next to a goal
@pytest.fixture
def hsr_in_the_living_room() -> HSRB:
    """
    The HSR in a kitchen environment of its own, standing in the living room.
    """
    world = WorldSpecification(
        world_source=KitchenEnvironment(),
        robots=[
            RobotSpecification(
                semantic_annotation_type=HSRB,
                odometry_T_robot_start=HomogeneousTransformationMatrix.from_xyz_rpy(
                    x=1.6, y=2.0
                ),
            )
        ],
    ).create_world()
    [robot] = world.get_semantic_annotations_by_type(HSRB)
    return robot


def test_drive_to_free_space_stands_beside_a_table_facing_it(
    hsr_in_the_living_room: HSRB,
):
    """
    The middle of the coffee table is no place for the base; the free floor nearest it
    is, and the robot faces the table from there.
    """
    robot = hsr_in_the_living_room
    world = robot._world
    table = world.get_semantic_annotation_by_name("coffee_table")
    living_room = world.get_semantic_annotation_by_name("living_room")
    middle = table.as_bounding_box_collection_in_frame(world.root).bounding_box().center
    free_space = living_room.floor.navigable_space(robot=robot, margin=0.0)
    expected = world.transform(
        free_space.nearest_free_point(
            point=Point2(middle.x, middle.y, reference_frame=world.root)
        ),
        world.root,
    )

    pose = drive_to_free_space(robot=robot, goal=table)

    position = world.transform(pose.position, world.root)
    assert np.allclose(position.to_np()[:2], expected.to_np()[:2])
    assert float(pose.yaw) == pytest.approx(
        np.arctan2(float(middle.y - position.y), float(middle.x - position.x))
    )


def test_drive_to_free_space_stands_in_the_middle_of_a_free_room(
    hsr_in_the_living_room: HSRB,
):
    """
    Where the middle of a room is free floor, the robot stands right there.
    """
    robot = hsr_in_the_living_room
    world = robot._world
    living_room = world.get_semantic_annotation_by_name("living_room")
    middle = (
        living_room.as_bounding_box_collection_in_frame(world.root)
        .bounding_box()
        .center
    )
    free_space = living_room.floor.navigable_space(robot=robot, margin=0.0)
    assert free_space.is_free(
        point=world.transform(
            Point2(middle.x, middle.y, reference_frame=world.root),
            free_space.search_space.reference_frame,
        )
    )

    pose = drive_to_free_space(robot=robot, goal=living_room)

    position = world.transform(pose.position, world.root)
    assert np.allclose(position.to_np()[:2], middle.to_np()[:2])


def test_drive_to_free_space_finds_no_place_for_a_goal_outside_every_room(
    hsr_in_the_living_room: HSRB,
):
    """
    A goal over no room's floor has no floor to stand on next to it.
    """
    world = hsr_in_the_living_room._world
    with world.modify_world():
        outside = Milk.create_with_new_body_in_world(
            name="outside",
            world=world,
            scale=Scale(0.1, 0.1, 0.2),
            world_root_T_self=HomogeneousTransformationMatrix.from_xyz_rpy(
                x=-10.0, y=-10.0
            ),
        )

    assert drive_to_free_space(robot=hsr_in_the_living_room, goal=outside) is None


# %% driving to the free spaces next to several goals in turn


@pytest.fixture
def hsr_east_of_the_sofa(
    kitchen_environment_with_rooms: World, hsr_world_copy: World
) -> HSRB:
    """
    The HSR in the world of :func:`kitchen_environment_with_rooms`, standing east of
    the living room, level with the sofa in its middle.
    """
    world = kitchen_environment_with_rooms
    world.merge_world(hsr_world_copy)
    [robot] = world.get_semantic_annotations_by_type(HSRB)
    robot.root.parent_connection.origin = HomogeneousTransformationMatrix.from_xyz_rpy(
        12.0, float(sofa_box(world).center.y), 0, reference_frame=world.root
    )
    return robot


def sofa_box(world: World) -> VolumetricBoundingBox:
    """
    :return: The bounding box of the sofa in the middle of the living room.
    """
    [sofa] = world.get_semantic_annotations_by_type(Sofa)
    return sofa.as_bounding_box_collection_in_frame(world.root).bounding_box()


def test_drive_to_free_spaces_drives_to_a_goal_from_the_goal_before(
    hsr_east_of_the_sofa: HSRB,
) -> None:
    """
    The robot parks at the living room as it does coming from its pose in the kitchen,
    which is not east of the sofa, though its base stands east of it.
    """
    robot = hsr_east_of_the_sofa
    world = robot._world
    [kitchen] = world.get_semantic_annotations_by_type(Kitchen)
    [living_room] = world.get_semantic_annotations_by_type(LivingRoom)

    at_kitchen, at_living_room = drive_to_free_spaces(
        robot=robot, goals=[kitchen, living_room], margin=0.1
    )

    expected = drive_to_free_space(
        robot=robot, goal=living_room, start=at_kitchen.position, margin=0.1
    )
    assert np.allclose(at_living_room.to_np(), expected.to_np())
    assert float(at_living_room.x) < sofa_box(world).max_x


def test_drive_to_free_spaces_drives_to_the_first_goal_from_the_start(
    hsr_east_of_the_sofa: HSRB,
) -> None:
    """
    Given a start west of the living room, the robot parks west of the sofa, though its
    base stands east of it.
    """
    robot = hsr_east_of_the_sofa
    world = robot._world
    [living_room] = world.get_semantic_annotations_by_type(LivingRoom)
    sofa = sofa_box(world)

    [at_living_room] = drive_to_free_spaces(
        robot=robot,
        goals=[living_room],
        start=Point2(8.0, float(sofa.center.y), reference_frame=world.root),
        margin=0.1,
    )

    assert float(at_living_room.x) < sofa.min_x


def test_drive_to_free_spaces_skips_a_goal_outside_every_room(
    hsr_east_of_the_sofa: HSRB,
) -> None:
    """
    A goal over no room's floor gets no pose, and the goal after it is driven to from
    the goal before it.
    """
    robot = hsr_east_of_the_sofa
    world = robot._world
    [kitchen] = world.get_semantic_annotations_by_type(Kitchen)
    [living_room] = world.get_semantic_annotations_by_type(LivingRoom)
    with world.modify_world():
        outside = Milk.create_with_new_body_in_world(
            name="outside",
            world=world,
            scale=Scale(0.1, 0.1, 0.2),
            world_root_T_self=HomogeneousTransformationMatrix.from_xyz_rpy(
                x=-10.0, y=-10.0
            ),
        )

    at_kitchen, at_outside, at_living_room = drive_to_free_spaces(
        robot=robot, goals=[kitchen, outside, living_room], margin=0.1
    )

    expected = drive_to_free_space(
        robot=robot, goal=living_room, start=at_kitchen.position, margin=0.1
    )
    assert at_outside is None
    assert np.allclose(at_living_room.to_np(), expected.to_np())
