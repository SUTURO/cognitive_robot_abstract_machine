"""
Geometric regression tests for the predefined kitchen environment.
"""

from __future__ import annotations

import numpy as np
import pytest
from semantic_digital_twin.predefined_maps.kitchen_environment import (
    KitchenEnvironment,
    WashingMachineLink,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Cooktop,
    CounterTop,
    KitchenIsland,
    ShelfLayer,
    WashingMachine,
)
from semantic_digital_twin.world import World

# %% mesh bounds


def visual_world_bounds(world: World, body_name: str) -> np.ndarray:
    """
    Return a body's visual mesh bounds in the world root frame.
    """
    body = world.get_body_by_name(name=body_name)
    mesh = body.visual.combined_mesh.copy()
    mesh.apply_transform(world.compute_forward_kinematics_np(root=world.root, tip=body))
    return mesh.bounds


# %% handle placement


def test_module_1_has_fixed_face_plate_above_door() -> None:
    """
    Module 1 should have a 14.3 cm face plate separated from its door.
    """
    world = KitchenEnvironment().create_world()
    face_plate_bounds = visual_world_bounds(world, "module_1_face_plate")
    door_bounds = visual_world_bounds(world, "module_1_door")

    assert np.isclose(np.ptp(face_plate_bounds[:, 2]), 0.143)
    assert np.isclose(face_plate_bounds[0, 2] - door_bounds[1, 2], 0.005)


@pytest.mark.parametrize("body_name", ["module_1_face_plate", "module_1_door"])
def test_module_1_front_piece_is_59_5_centimeters_wide(body_name: str) -> None:
    """
    Each Module 1 front piece should be narrower than the cabinet carcass.
    """
    world = KitchenEnvironment().create_world()
    body = world.get_body_by_name(name=body_name)

    assert np.isclose(body.visual.combined_mesh.extents[1], 0.595)


def test_module_1_handle_top_matches_scan_inset() -> None:
    """
    The Module 1 handle should be inset from the shortened door's top edge.
    """
    world = KitchenEnvironment().create_world()
    handle_bounds = visual_world_bounds(world, "module_1_handle")
    door_bounds = visual_world_bounds(world, "module_1_door")

    assert np.isclose(door_bounds[1, 2] - handle_bounds[1, 2], 0.044)


@pytest.mark.parametrize(
    ("handle_name", "door_name"),
    [
        ("dishwasher_handle", "dishwasher_door"),
        ("oven_handle", "oven_door"),
        ("module_1_handle", "module_1_door"),
        ("oven_cabinet_handle", "oven_cabinet_door"),
    ],
)
def test_horizontal_door_handle_fits_within_door_width(
    handle_name: str, door_name: str
) -> None:
    """
    A full-width horizontal handle should not extend beyond either door edge.
    """
    world = KitchenEnvironment().create_world()
    handle_bounds = visual_world_bounds(world, handle_name)
    door_bounds = visual_world_bounds(world, door_name)

    assert handle_bounds[0, 0] >= door_bounds[0, 0]
    assert handle_bounds[1, 0] <= door_bounds[1, 0]


def test_fridge_door_handle_is_near_free_edge() -> None:
    """
    The vertical fridge handle should be inset from the edge opposite its hinge.
    """
    world = KitchenEnvironment().create_world()
    handle_bounds = visual_world_bounds(world, "fridge_door_handle")
    door_bounds = visual_world_bounds(world, "fridge_door")

    handle_center_x = handle_bounds[:, 0].mean()
    assert np.isclose(door_bounds[1, 0] - handle_center_x, 0.041)


def test_dishwasher_handle_lies_where_the_scan_shows_it() -> None:
    """
    The grip of the dishwasher handle has the centre and length of the laser scan of the
    lab.
    """
    world = KitchenEnvironment().create_world()
    bounds = visual_world_bounds(world, "dishwasher_handle")
    center = bounds.mean(axis=0)

    assert center[0] == pytest.approx(2.106, abs=0.005)
    assert center[2] == pytest.approx(0.764, abs=0.005)
    assert np.ptp(bounds[:, 0]) == pytest.approx(0.505, abs=0.005)


def test_counter_cabinets_stand_side_by_side_without_overlap() -> None:
    """
    The dishwasher starts where the first cabinet ends and ends where the third starts.
    """
    world = KitchenEnvironment().create_world()
    first, dishwasher, third = [
        visual_world_bounds(world, name)
        for name in ("module_1_cabinet", "dishwasher", "module_3_cabinet")
    ]

    assert np.isclose(first[1, 0], dishwasher[0, 0])
    assert np.isclose(dishwasher[1, 0], third[0, 0])


# %% the kitchen island


def test_the_sideboard_is_a_kitchen_island_built_from_its_corpus_under_its_worktop() -> (
    None
):
    """
    The sideboard is the kitchen island: its corpus is the cabinet built into it and its
    worktop is the island's counter top, as in the other modelled kitchens.
    """
    world = KitchenEnvironment().create_world()
    [island] = world.get_semantic_annotations_by_type(
        semantic_annotation_type=KitchenIsland
    )

    assert island.cabinets == [
        world.get_semantic_annotation_by_name(name="sideboard_cabinet")
    ]
    assert island.counter_top is world.get_semantic_annotation_by_name(name="sideboard")
    assert isinstance(island.counter_top, CounterTop)


def test_the_island_worktop_still_carries_its_cooktop() -> None:
    """
    Naming the worktop a counter top must not lose what stands on it.
    """
    world = KitchenEnvironment().create_world()
    worktop = world.get_semantic_annotation_by_name(name="sideboard")

    assert worktop.get_objects_of_type(object_type=Cooktop) == [
        world.get_semantic_annotation_by_name(name="sideboard_cooktop")
    ]


# %% the washing machine


def test_washing_machine_door_and_drawer_move_on_their_joints() -> None:
    """
    The washing machine's door turns on a hinge and its detergent drawer slides, each
    carrying its handle.
    """
    world = KitchenEnvironment().create_world()
    [washing_machine] = world.get_semantic_annotations_by_type(
        semantic_annotation_type=WashingMachine
    )
    [door] = washing_machine.doors
    [drawer] = washing_machine.drawers

    assert washing_machine.root == world.get_body_by_name(name=WashingMachineLink.BODY)
    assert door.root.parent_connection.behaves_like_a_revolute_connection
    assert drawer.root.parent_connection.behaves_like_a_prismatic_connection
    assert door.handle.root.parent_kinematic_structure_entity == door.root
    assert drawer.handle.root.parent_kinematic_structure_entity == drawer.root


# %% the washing machine


def test_washing_machine_door_and_drawer_move_on_their_joints() -> None:
    """
    The washing machine's door turns on a hinge and its detergent drawer slides, each
    carrying its handle.
    """
    world = KitchenEnvironment().create_world()
    [washing_machine] = world.get_semantic_annotations_by_type(
        semantic_annotation_type=WashingMachine
    )
    [door] = washing_machine.doors
    [drawer] = washing_machine.drawers

    assert washing_machine.root == world.get_body_by_name(name=WashingMachineLink.BODY)
    assert door.root.parent_connection.behaves_like_a_revolute_connection
    assert drawer.root.parent_connection.behaves_like_a_prismatic_connection
    assert door.handle.root.parent_kinematic_structure_entity == door.root
    assert drawer.handle.root.parent_kinematic_structure_entity == drawer.root


def test_washing_machine_stands_clear_of_the_desk_and_the_wall() -> None:
    """
    The washing machine stands beside the desk and in front of the wall behind both,
    touching neither.
    """
    world = KitchenEnvironment().create_world()
    washing_machine = visual_world_bounds(world, WashingMachineLink.BODY)
    desk = visual_world_bounds(world, "desk")
    wall = visual_world_bounds(world, "south_wall6")

    assert washing_machine[0, 1] > desk[1, 1]
    assert washing_machine[0, 0] > wall[1, 0]


def test_washing_machine_stands_at_its_measured_position() -> None:
    """
    The body of the washing machine is centred on its measured position along the wall.
    """
    kitchen = KitchenEnvironment()
    world = kitchen.create_world()
    bounds = visual_world_bounds(world, WashingMachineLink.BODY)

    assert bounds[:, 1].mean() == pytest.approx(
        kitchen.measurements.washing_machine_center_y, abs=0.005
    )


# %% fixtures


@pytest.fixture(scope="module")
def kitchen() -> KitchenEnvironment:
    """
    The environment whose world the tests build.
    """
    return KitchenEnvironment()


@pytest.fixture(scope="module")
def kitchen_world(
    kitchen: KitchenEnvironment,
) -> World:
    """
    The world of the kitchen with its default measurements.
    """
    return kitchen.create_world()


def collision_world_bounds(world: World, body_name: str) -> np.ndarray:
    """
    Return a body's collision mesh bounds in the world root frame.
    """
    body = world.get_body_by_name(name=body_name)
    mesh = body.collision.combined_mesh.copy()
    mesh.apply_transform(world.compute_forward_kinematics_np(root=world.root, tip=body))
    return mesh.bounds


# %% cupboard


def test_cupboard_has_no_doors_by_default(kitchen_world: World) -> None:
    """
    By default the cupboard is open: it carries no door.
    """
    cupboard = kitchen_world.get_semantic_annotation_by_name(name="cupboard")

    assert cupboard.doors == []


def test_cupboard_keeps_its_shelf_layers(
    kitchen: KitchenEnvironment,
    kitchen_world: World,
) -> None:
    """
    Removing the doors keeps all measured shelf layers inside the cupboard.
    """
    cupboard = kitchen_world.get_semantic_annotation_by_name(name="cupboard")

    assert {
        shelf.name.name
        for shelf in cupboard.get_objects_of_type(object_type=ShelfLayer)
    } == {
        f"cupboard_shelf_{index}"
        for index in range(len(kitchen.measurements.cupboard_shelf_center_heights))
    }


def test_cupboard_with_doors_hinges_two_doors() -> None:
    """
    Asking for cupboard doors hinges both of them to the cupboard.
    """
    world = KitchenEnvironment(cupboard_has_doors=True).create_world()
    cupboard = world.get_semantic_annotation_by_name(name="cupboard")

    assert {door.name.name for door in cupboard.doors} == {
        "cupboard_door_left",
        "cupboard_door_right",
    }


def test_cupboard_plinth_is_solid_up_to_its_height(
    kitchen: KitchenEnvironment,
    kitchen_world: World,
) -> None:
    """
    No gap is left under the lowest shelf layer.
    """
    bounds = collision_world_bounds(kitchen_world, "cupboard_plinth")

    assert np.allclose(bounds[:, 2], [0.0, kitchen.cupboard_plinth_height])


# %% placements


def test_cupboard_stands_at_its_measured_centre(
    kitchen: KitchenEnvironment,
    kitchen_world: World,
) -> None:
    """
    The cupboard carcass is centred on its measured position.
    """
    bounds = collision_world_bounds(kitchen_world, "cupboard")

    assert np.allclose(
        bounds[:, :2].mean(axis=0),
        [
            kitchen.measurements.cupboard_center_x,
            kitchen.measurements.cupboard_center_y,
        ],
    )


def test_kitchen_run_backs_onto_its_wall(
    kitchen: KitchenEnvironment,
    kitchen_world: World,
) -> None:
    """
    The refrigerator and the worktop of the kitchen run stand against the wall behind
    them.
    """
    wall_interior_y = kitchen.measurements.wall_interior_y

    for body_name in ("refrigerator", "counter_top"):
        bounds = collision_world_bounds(kitchen_world, body_name)
        assert np.isclose(bounds[0, 1], wall_interior_y)


def test_window_sill_starts_at_its_measured_edge(
    kitchen: KitchenEnvironment,
    kitchen_world: World,
) -> None:
    """
    The sill edge facing the room lies at its measured position.
    """
    bounds = collision_world_bounds(kitchen_world, "north_window_2_sill")

    assert np.isclose(
        bounds[0, 0],
        kitchen.measurements.window_wall.sill_front_x,
    )


@pytest.mark.parametrize(
    "floor_name", ["kitchen_floor", "living_room_floor", "bathroom_floor"]
)
def test_floor_reaches_the_window_wall(
    kitchen: KitchenEnvironment,
    kitchen_world: World,
    floor_name: str,
) -> None:
    """
    No strip is left between a floor and the window wall.
    """
    bounds = collision_world_bounds(kitchen_world, floor_name)

    assert np.isclose(bounds[1, 0], kitchen.measurements.window_wall.interior_x)


def test_refrigerator_starts_at_its_measured_side(
    kitchen: KitchenEnvironment,
    kitchen_world: World,
) -> None:
    """
    The refrigerator side facing the refrigerator wall lies at its measured position.
    """
    bounds = collision_world_bounds(kitchen_world, "refrigerator")

    assert np.isclose(bounds[0, 0], kitchen.measurements.refrigerator_left_x)


def test_coffee_table_stands_at_its_measured_centre(
    kitchen: KitchenEnvironment,
    kitchen_world: World,
) -> None:
    """
    The coffee table top is centred on its measured position.
    """
    bounds = collision_world_bounds(kitchen_world, "coffee_table")

    assert np.allclose(
        bounds[:, :2].mean(axis=0),
        [
            kitchen.measurements.coffee_table_center_x,
            kitchen.measurements.coffee_table_center_y,
        ],
    )


@pytest.mark.parametrize("table_name", ["desk", "cooking_table"])
def test_table_lies_at_its_measured_pose(
    kitchen: KitchenEnvironment, kitchen_world: World, table_name: str
) -> None:
    """
    The table plate has its measured centre, orientation and surface height.
    """
    measurements = kitchen.measurements
    body = kitchen_world.get_semantic_annotation_by_name(name=table_name).root
    pose = kitchen_world.compute_forward_kinematics_np(
        root=kitchen_world.root, tip=body
    )
    bounds = collision_world_bounds(kitchen_world, table_name)

    assert np.allclose(
        pose[:2, 3],
        [
            getattr(measurements, f"{table_name}_center_x"),
            getattr(measurements, f"{table_name}_center_y"),
        ],
    )
    assert pose[1, 0] / pose[0, 0] == pytest.approx(
        np.tan(getattr(measurements, f"{table_name}_yaw"))
    )
    assert np.isclose(
        bounds[1, 2], getattr(measurements, f"{table_name}_surface_height")
    )


@pytest.mark.parametrize("side_name", ["left", "right"])
def test_cooking_table_module_stays_under_the_plate(
    kitchen_world: World, side_name: str
) -> None:
    """
    A side module of the cooking table does not stick out from under the plate.
    """
    plate = collision_world_bounds(kitchen_world, "cooking_table")
    module = collision_world_bounds(kitchen_world, f"cooking_mod_{side_name}")

    assert (module[0, :2] >= plate[0, :2] - 1e-6).all()
    assert (module[1, :2] <= plate[1, :2] + 1e-6).all()


# %% dining table


def test_dining_table_surface_lies_at_its_measured_height(
    kitchen: KitchenEnvironment,
    kitchen_world: World,
) -> None:
    """
    The top face of the dining table plate lies at its measured height.
    """
    bounds = collision_world_bounds(kitchen_world, "dining_table")

    assert np.isclose(
        bounds[1, 2],
        kitchen.measurements.dining_table_surface_height,
    )


@pytest.mark.parametrize("leg_index", range(4))
def test_dining_table_leg_reaches_from_floor_to_plate(
    kitchen_world: World, leg_index: int
) -> None:
    """
    A leg stands on the floor and ends at the underside of the plate.
    """
    plate = collision_world_bounds(kitchen_world, "dining_table")
    leg = collision_world_bounds(kitchen_world, f"dining_table_leg_{leg_index}")

    assert np.allclose(leg[:, 2], [0.0, plate[0, 2]], atol=1e-6)


# %% walls


def test_wall_beside_the_refrigerator_return_meets_it(
    kitchen_world: World,
) -> None:
    """
    No gap is left between the refrigerator wall return and the wall that runs on to the
    door.
    """
    wall_return = collision_world_bounds(kitchen_world, "south_wall2")
    wall = collision_world_bounds(kitchen_world, "south_wall3")

    assert wall[0, 1] <= wall_return[0, 1]


def test_lower_door_jamb_stands_at_its_measured_position(
    kitchen: KitchenEnvironment, kitchen_world: World
) -> None:
    """
    The lower jamb of the door lies at its measured position and the wall below it ends
    there.
    """
    jamb = collision_world_bounds(kitchen_world, "south_wall4")
    wall = collision_world_bounds(kitchen_world, "south_wall3")

    assert np.isclose(
        jamb[:, 1].mean(), kitchen.measurements.south_door_lower_jamb_center_y
    )
    # The wall is slightly turned, so its outermost corner is not exactly at its end.
    assert np.isclose(wall[1, 1], jamb[1, 1], atol=1e-3)


def test_curved_corner_matches_its_measured_circle(
    kitchen: KitchenEnvironment, kitchen_world: World
) -> None:
    """
    The curved wall corner is centred on its measured centre with its measured radius.
    """
    bounds = collision_world_bounds(kitchen_world, "north_west_wall_body")

    assert np.allclose(
        bounds[:, :2].mean(axis=0),
        [
            kitchen.measurements.curved_corner_center_x,
            kitchen.measurements.curved_corner_center_y,
        ],
    )
    assert np.isclose(
        np.ptp(bounds[:, 0]) / 2, kitchen.measurements.curved_corner_radius
    )


@pytest.mark.parametrize(("wall_name", "axis"), [("west_wall", 0), ("north_wall", 1)])
def test_wall_runs_into_the_curved_corner(
    kitchen: KitchenEnvironment, kitchen_world: World, wall_name: str, axis: int
) -> None:
    """
    The west wall and the window wall both reach past the curved corner's rim, so no gap
    is left beside it.
    """
    wall = collision_world_bounds(kitchen_world, wall_name)
    corner_center = [
        kitchen.measurements.curved_corner_center_x,
        kitchen.measurements.curved_corner_center_y,
    ][axis]

    assert wall[1, axis] > corner_center - kitchen.measurements.curved_corner_radius


@pytest.mark.parametrize("floor_name", ["bed_room_floor", "bathroom_floor"])
def test_floor_reaches_the_west_wall(
    kitchen: KitchenEnvironment, kitchen_world: World, floor_name: str
) -> None:
    """
    No strip is left between a floor and the west wall, which lies at its measured
    plane.
    """
    floor = collision_world_bounds(kitchen_world, floor_name)
    wall = collision_world_bounds(kitchen_world, "west_wall")

    assert np.isclose(wall[0, 1], kitchen.measurements.west_wall_interior_y)
    assert np.isclose(floor[1, 1], wall[0, 1])


@pytest.mark.parametrize("name", ["west_wall_projection", "west_wall_panel"])
def test_west_wall_section_stands_between_its_measured_plane_and_the_wall(
    kitchen: KitchenEnvironment, kitchen_world: World, name: str
) -> None:
    """
    A projecting section of the west wall starts at its measured plane and reaches the
    wall behind it.
    """
    section = collision_world_bounds(kitchen_world, name)
    wall = collision_world_bounds(kitchen_world, "west_wall")

    assert np.isclose(
        section[0, 1], getattr(kitchen.measurements, f"{name}_interior_y")
    )
    assert np.isclose(section[1, 1], wall[0, 1])


def test_west_wall_projection_starts_above_the_panel(
    kitchen: KitchenEnvironment, kitchen_world: World
) -> None:
    """
    The projecting section starts at its measured height, the panel stands on the floor.
    """
    projection = collision_world_bounds(kitchen_world, "west_wall_projection")
    panel = collision_world_bounds(kitchen_world, "west_wall_panel")

    assert np.allclose(
        projection[:, 2], [kitchen.measurements.west_wall_projection_bottom_height, 3.0]
    )
    assert np.allclose(
        panel[:, 2], [0.0, kitchen.measurements.west_wall_panel_top_height]
    )


def test_aisle_between_worktop_run_and_island_has_its_scanned_width(
    kitchen_world: World,
) -> None:
    """
    The cabinet fronts and the island corpus are 2.06 m apart in the laser scan of the
    lab.
    """
    cabinet = collision_world_bounds(kitchen_world, "module_3_cabinet")
    island = collision_world_bounds(kitchen_world, "sideboard_drawer_1_1")

    assert island[0, 1] - cabinet[1, 1] == pytest.approx(2.06, abs=0.03)


def test_upper_door_jamb_stands_at_its_measured_position(
    kitchen: KitchenEnvironment, kitchen_world: World
) -> None:
    """
    The upper jamb of the door lies at its measured position and the wall above it
    starts there.
    """
    jamb = collision_world_bounds(kitchen_world, "south_wall5")
    wall = collision_world_bounds(kitchen_world, "south_wall6")

    assert np.isclose(
        jamb[:, 1].mean(), kitchen.measurements.south_door_upper_jamb_center_y
    )
    assert np.isclose(wall[0, 1], jamb[0, 1])


@pytest.mark.parametrize(
    "wall_name",
    ["south_wall3", "south_wall6", "south_wall6_upper", "south_wall7", "middle_wall"],
)
def test_partition_face_follows_its_measured_line(
    kitchen: KitchenEnvironment, kitchen_world: World, wall_name: str
) -> None:
    """
    Both ends of the partition face towards root +X lie on the measured line.
    """
    face = getattr(kitchen.measurements, f"{wall_name}_face")
    body = kitchen_world.get_body_by_name(name=wall_name)
    root_T_body = kitchen_world.compute_forward_kinematics_np(
        root=kitchen_world.root, tip=body
    )
    [[_, start_y, _], [front_x, end_y, _]] = body.collision.combined_mesh.bounds

    for along_wall in (start_y, end_y):
        x, y = (root_T_body @ [front_x, along_wall, 0.0, 1.0])[:2]
        assert np.isclose(x, face.coordinate_at(along_wall_y=y))


def test_west_wall_floor_strip_spans_its_measured_heights(
    kitchen: KitchenEnvironment, kitchen_world: World
) -> None:
    """
    The strip along the floor stands out from the west wall at its measured plane and
    heights, within reach of the robot's laser.
    """
    strip = collision_world_bounds(kitchen_world, "west_wall_floor_strip")
    measurements = kitchen.measurements

    assert np.isclose(strip[0, 1], measurements.west_wall_floor_strip_interior_y)
    assert np.allclose(
        strip[:, 2],
        [
            measurements.west_wall_floor_strip_bottom_height,
            measurements.west_wall_floor_strip_top_height,
        ],
    )


# %% coffee table and desk legs


def test_coffee_table_surface_lies_at_its_measured_height(
    kitchen: KitchenEnvironment, kitchen_world: World
) -> None:
    """
    The top face of the coffee table plate lies at its measured height.
    """
    bounds = collision_world_bounds(kitchen_world, "coffee_table")

    assert np.isclose(bounds[1, 2], kitchen.measurements.coffee_table_surface_height)


def test_coffee_table_shelf_layers_lie_at_their_measured_heights(
    kitchen: KitchenEnvironment, kitchen_world: World
) -> None:
    """
    The top faces of the middle shelf and of the bottom board of the coffee table lie at
    their measured heights.
    """
    shelf = collision_world_bounds(kitchen_world, "coffee_table_shelf")
    bottom_board = collision_world_bounds(kitchen_world, "coffee_table_floor")
    measurements = kitchen.measurements

    assert np.isclose(shelf[1, 2], measurements.coffee_table_shelf_surface_height)
    assert np.isclose(
        bottom_board[1, 2], measurements.coffee_table_bottom_board_surface_height
    )


def test_coffee_table_divider_closes_its_compartment(kitchen_world: World) -> None:
    """
    The divider ends flush with the side walls of the closed compartment and reaches
    from one of them to the other.
    """
    divider = collision_world_bounds(kitchen_world, "coffee_table_divider_body")
    left_wall = collision_world_bounds(
        kitchen_world, "coffee_table_wall_long_left_body"
    )
    right_wall = collision_world_bounds(
        kitchen_world, "coffee_table_wall_long_right_body"
    )

    assert np.isclose(divider[1, 1], left_wall[1, 1])
    assert np.isclose(divider[1, 1], right_wall[1, 1])
    assert np.isclose(divider[0, 0], right_wall[1, 0])
    assert np.isclose(divider[1, 0], left_wall[0, 0])


def test_desk_stands_on_two_legs_that_reach_the_plate(kitchen_world: World) -> None:
    """
    The desk has two legs, each from the floor to the underside of the plate.
    """
    desk = kitchen_world.get_semantic_annotation_by_name(name="desk")
    plate = collision_world_bounds(kitchen_world, "desk")
    leg_names = {leg.name.name for leg in desk.legs}

    assert leg_names == {"desk_leg_0", "desk_leg_1"}
    for leg_name in leg_names:
        leg = collision_world_bounds(kitchen_world, leg_name)
        assert np.allclose(leg[:, 2], [0.0, plate[0, 2]])
