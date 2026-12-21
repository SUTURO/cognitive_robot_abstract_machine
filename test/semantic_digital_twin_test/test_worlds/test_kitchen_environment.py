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
    WashingMachine,
    ShelfLayer,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import (
    PrismaticConnection,
    RevoluteConnection,
)

# %% mesh bounds


def visual_world_bounds(world: World, body_name: str) -> np.ndarray:
    """
    Return a body's visual mesh bounds in the world root frame.
    """
    body = world.get_body_by_name(body_name)
    mesh = body.visual.combined_mesh.copy()
    mesh.apply_transform(world.compute_forward_kinematics_np(world.root, body))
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
    body = world.get_body_by_name(body_name)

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


# %% the kitchen island


def test_the_sideboard_is_a_kitchen_island_built_from_its_corpus_under_its_worktop() -> (
    None
):
    """
    The sideboard is the kitchen island: its corpus is the cabinet built into it and its
    worktop is the island's counter top, as in the other modelled kitchens.
    """
    world = KitchenEnvironment().create_world()
    [island] = world.get_semantic_annotations_by_type(KitchenIsland)

    assert island.cabinets == [
        world.get_semantic_annotation_by_name("sideboard_cabinet")
    ]
    assert island.counter_top is world.get_semantic_annotation_by_name("sideboard")
    assert isinstance(island.counter_top, CounterTop)


def test_the_island_worktop_still_carries_its_cooktop() -> None:
    """
    Naming the worktop a counter top must not lose what stands on it.
    """
    world = KitchenEnvironment().create_world()
    worktop = world.get_semantic_annotation_by_name("sideboard")

    assert worktop.get_objects_of_type(Cooktop) == [
        world.get_semantic_annotation_by_name("sideboard_cooktop")
    ]


# %% the washing machine


def test_washing_machine_door_and_drawer_move_on_their_joints() -> None:
    """
    The washing machine's door turns on a hinge and its detergent drawer slides, each
    carrying its handle.
    """
    world = KitchenEnvironment().create_world()
    [washing_machine] = world.get_semantic_annotations_by_type(WashingMachine)
    [door] = washing_machine.doors
    [drawer] = washing_machine.drawers

    assert washing_machine.root == world.get_body_by_name(WashingMachineLink.BODY)
    assert isinstance(door.root.parent_connection, RevoluteConnection)
    assert isinstance(drawer.root.parent_connection, PrismaticConnection)
    assert door.handle.root.parent_kinematic_structure_entity == door.root
    assert drawer.handle.root.parent_kinematic_structure_entity == drawer.root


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
    body = world.get_body_by_name(body_name)
    mesh = body.collision.combined_mesh.copy()
    mesh.apply_transform(world.compute_forward_kinematics_np(world.root, body))
    return mesh.bounds


# %% cupboard


def test_cupboard_has_no_doors_by_default(kitchen_world: World) -> None:
    """
    By default the cupboard is open: it carries no door.
    """
    cupboard = kitchen_world.get_semantic_annotation_by_name("cupboard")

    assert cupboard.doors == []


def test_cupboard_keeps_its_shelf_layers(
    kitchen: KitchenEnvironment,
    kitchen_world: World,
) -> None:
    """
    Removing the doors keeps all measured shelf layers inside the cupboard.
    """
    cupboard = kitchen_world.get_semantic_annotation_by_name("cupboard")

    assert {shelf.name.name for shelf in cupboard.get_objects_of_type(ShelfLayer)} == {
        f"cupboard_shelf_{index}"
        for index in range(len(kitchen.measurements.cupboard_shelf_center_heights))
    }


def test_cupboard_with_doors_hinges_two_doors() -> None:
    """
    Asking for cupboard doors hinges both of them to the cupboard.
    """
    world = KitchenEnvironment(cupboard_has_doors=True).create_world()
    cupboard = world.get_semantic_annotation_by_name("cupboard")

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
    assert np.isclose(wall[1, 1], jamb[1, 1])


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
