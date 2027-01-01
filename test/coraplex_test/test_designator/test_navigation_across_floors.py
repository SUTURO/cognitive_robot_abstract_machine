"""
Tests for planning a drive that leaves the floor it starts on.
"""

from __future__ import annotations

import numpy as np
import pytest

from coraplex.robot_plans.actions.core.exceptions import (
    NavigationGoalOutsideFreeSpace,
    NoPathToNavigationGoal,
)
from coraplex.robot_plans.actions.core.navigation import (
    PathPlanningNavigateAction,
)
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from semantic_digital_twin.predefined_maps.kitchen_environment import (
    KitchenEnvironment,
)
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.geometry import Color, Scale
from ...plan_running import expand, robot_extensions

pytestmark = pytest.mark.skipif(
    not HSRB.is_description_installed(),
    reason="The description of the HSR is not installed",
)

# %% the drive


@pytest.fixture
def kitchen_lab() -> World:
    """
    The kitchen lab with the HSR in its kitchen.
    """
    world = WorldSpecification(world_source=KitchenEnvironment()).create_world()
    RobotSpecification(
        semantic_annotation_type=HSRB,
        odometry_T_robot_start=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=0.4
        ),
    ).spawn(world=world)
    return world


def planned_positions(world: World) -> np.ndarray:
    """
    :param world: The kitchen lab with the HSR.
    :return: The x and y of the start and of the poses a drive from the kitchen into the
        living room goes through.
    """
    [robot] = world.get_semantic_annotations_by_type(semantic_annotation_type=HSRB)
    action = PathPlanningNavigateAction(
        planar_goal_pose=Pose2Dimensional.from_xy_yaw(
            x=3.7, y=3.2, reference_frame=world.root
        ),
        obstacle_clearance=0.05,
    )
    expand(action, robot_extensions(robot))
    start = robot.root.global_pose.position.to_np()[:2]
    positions = [
        world.transform(
            spatial_object=pose.pose, target_frame=world.root
        ).position.to_np()[:2]
        for pose in action._path()
    ]
    return np.array([start, *positions], dtype=float)


# %% planning


def test_path_leads_from_one_floor_to_another(kitchen_lab):
    """
    A drive to a goal on another floor ends at that goal.
    """
    positions = planned_positions(kitchen_lab)

    assert positions[-1] == pytest.approx([3.7, 3.2], abs=0.01)


def test_path_leads_around_an_obstacle_on_the_straight_line(kitchen_lab):
    """
    The base's radius and the clearance are kept from a box standing on the straight
    line to the goal.
    """
    obstacle_position = np.array([2.0, 1.55])
    side_length = 0.3
    BodySpecification.box(
        name="obstacle",
        scale=Scale(x=side_length, y=side_length, z=1.0),
        color=Color(hue=0.0, saturation=1.0, value=1.0),
    ).spawn(
        world=kitchen_lab,
        parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=obstacle_position[0], y=obstacle_position[1], z=0.5
        ),
    )
    [robot] = kitchen_lab.get_semantic_annotations_by_type(
        semantic_annotation_type=HSRB
    )

    positions = planned_positions(kitchen_lab)

    samples = np.concatenate(
        [np.linspace(start, end, 200) for start, end in zip(positions, positions[1:])]
    )
    outside = np.maximum(np.abs(samples - obstacle_position) - side_length / 2, 0)
    assert (
        np.linalg.norm(outside, axis=1).min()
        >= robot.mobile_base.base_radius + 0.05 - 1e-3
    )


def test_a_goal_walled_off_from_the_robot_is_refused(kitchen_lab: World) -> None:
    """
    A goal the base can stand at, but that walls on all sides cut off, is a goal the
    robot cannot reach rather than a crash of the planning.
    """
    distance_to_wall, wall_thickness = 0.7, 0.1
    wall_length = 2 * distance_to_wall + wall_thickness
    for side, (x_direction, y_direction) in enumerate(
        [(1, 0), (-1, 0), (0, 1), (0, -1)]
    ):
        BodySpecification.box(
            name=f"wall_around_goal_{side}",
            scale=Scale(
                x=wall_thickness if x_direction else wall_length,
                y=wall_thickness if y_direction else wall_length,
                z=1.0,
            ),
        ).spawn(
            world=kitchen_lab,
            parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=3.7 + x_direction * distance_to_wall,
                y=3.2 + y_direction * distance_to_wall,
                z=0.5,
            ),
        )

    with pytest.raises(NoPathToNavigationGoal) as raised:
        planned_positions(kitchen_lab)

    assert raised.value.goal.position.to_np()[:2] == pytest.approx([3.7, 3.2])


# %% starting close to an obstacle


def spawn_box_ahead_of_robot(*, world: World, distance: float) -> float:
    """
    Puts a tall box in front of the HSR, ``distance`` away from its center.

    :param world: The kitchen lab with the HSR.
    :param distance: How far the center of the base is from the box, along x.
    :return: The side length of the box.
    """
    [robot] = world.get_semantic_annotations_by_type(semantic_annotation_type=HSRB)
    side_length = 0.3
    start = robot.root.global_pose.position.to_np()[:2]
    BodySpecification.box(
        name="obstacle_at_start",
        scale=Scale(x=side_length, y=side_length, z=1.0),
        color=Color(hue=0.0, saturation=1.0, value=1.0),
    ).spawn(
        world=world,
        parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=start[0] + distance + side_length / 2, y=start[1], z=0.5
        ),
    )
    return side_length


def test_drive_leaves_an_obstacle_closer_than_the_clearance(kitchen_lab):
    """
    A base that starts between its radius and the clearance from a box drives away from
    it and to the goal, without touching the box.
    """
    [robot] = kitchen_lab.get_semantic_annotations_by_type(
        semantic_annotation_type=HSRB
    )
    base_radius = robot.mobile_base.base_radius
    side_length = spawn_box_ahead_of_robot(
        world=kitchen_lab, distance=base_radius + 0.03
    )
    box_center = robot.root.global_pose.position.to_np()[:2] + [
        base_radius + 0.03 + side_length / 2,
        0.0,
    ]

    positions = planned_positions(kitchen_lab)

    samples = np.concatenate(
        [np.linspace(start, end, 200) for start, end in zip(positions, positions[1:])]
    )
    outside = np.maximum(np.abs(samples - box_center) - side_length / 2, 0)
    assert positions[-1] == pytest.approx([3.7, 3.2], abs=0.01)
    assert outside.max(axis=1).min() >= base_radius - 1e-3


# %% arriving close to an obstacle


def spawn_box_beyond_goal(
    *, world: World, distance: float, side_length: float = 0.3
) -> np.ndarray:
    """
    Puts a tall box east of the goal of :func:`planned_positions`.

    :param world: The kitchen lab with the HSR.
    :param distance: How far the goal is from the box, along x.
    :param side_length: The side length of the box.
    :return: The x and y of the center of the box.
    """
    box_center = np.array([3.7 + distance + side_length / 2, 3.2])
    BodySpecification.box(
        name="obstacle_at_goal",
        scale=Scale(x=side_length, y=side_length, z=1.0),
        color=Color(hue=0.0, saturation=1.0, value=1.0),
    ).spawn(
        world=world,
        parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=box_center[0], y=box_center[1], z=0.5
        ),
    )
    return box_center


def test_drive_reaches_a_goal_closer_to_an_obstacle_than_the_clearance(kitchen_lab):
    """
    A goal between the base's radius and the clearance from a box is reached, the last
    stretch driven straight in, without touching the box.
    """
    [robot] = kitchen_lab.get_semantic_annotations_by_type(
        semantic_annotation_type=HSRB
    )
    base_radius = robot.mobile_base.base_radius
    side_length = 0.3
    box_center = spawn_box_beyond_goal(
        world=kitchen_lab, distance=base_radius + 0.03, side_length=side_length
    )

    positions = planned_positions(kitchen_lab)

    samples = np.concatenate(
        [np.linspace(start, end, 200) for start, end in zip(positions, positions[1:])]
    )
    outside = np.maximum(np.abs(samples - box_center) - side_length / 2, 0)
    assert positions[-1] == pytest.approx([3.7, 3.2], abs=0.01)
    assert outside.max(axis=1).min() >= base_radius - 1e-3


def test_goal_within_the_base_radius_of_an_obstacle_is_refused(kitchen_lab):
    """
    A goal closer to a box than the base's radius cannot be stood at, whatever the
    clearance.
    """
    [robot] = kitchen_lab.get_semantic_annotations_by_type(
        semantic_annotation_type=HSRB
    )
    spawn_box_beyond_goal(
        world=kitchen_lab, distance=robot.mobile_base.base_radius - 0.05
    )

    with pytest.raises(NavigationGoalOutsideFreeSpace):
        planned_positions(kitchen_lab)


# %% a wall between a place and the nearest point keeping the clearance


def spawn_thin_walls_beside(
    *, world: World, position: np.ndarray, distance: float
) -> None:
    """
    Puts a long, thin wall on either side of a position, so that the nearest point
    keeping the clearance lies behind one of them.

    :param world: The kitchen lab with the HSR.
    :param position: The x and y of the middle between the walls.
    :param distance: How far each wall is from the position, along x.
    """
    thickness = 0.02
    for side in (-1, 1):
        BodySpecification.box(
            name=f"thin_wall_{side}",
            scale=Scale(x=thickness, y=1.6, z=1.0),
        ).spawn(
            world=world,
            parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=position[0] + side * (distance + thickness / 2), y=position[1], z=0.5
            ),
        )


def test_a_goal_is_not_reached_through_a_thin_wall(kitchen_lab: World) -> None:
    """
    A goal between two walls that the base fits between, but not with the clearance, is
    refused rather than reached straight through one of them.
    """
    [robot] = kitchen_lab.get_semantic_annotations_by_type(
        semantic_annotation_type=HSRB
    )
    spawn_thin_walls_beside(
        world=kitchen_lab,
        position=np.array([3.7, 3.2]),
        distance=robot.mobile_base.base_radius + 0.03,
    )

    with pytest.raises(NoPathToNavigationGoal):
        planned_positions(kitchen_lab)


def test_a_start_is_not_left_through_a_thin_wall(kitchen_lab: World) -> None:
    """
    A drive that begins between two walls that the base fits between, but not with the
    clearance, does not lead straight through one of them.
    """
    [robot] = kitchen_lab.get_semantic_annotations_by_type(
        semantic_annotation_type=HSRB
    )
    start = Pose2Dimensional.from_xy_yaw(x=3.7, y=3.2, reference_frame=kitchen_lab.root)
    spawn_thin_walls_beside(
        world=kitchen_lab,
        position=start.position.to_np()[:2],
        distance=robot.mobile_base.base_radius + 0.03,
    )
    action = PathPlanningNavigateAction(
        start=start,
        planar_goal_pose=Pose2Dimensional.from_xy_yaw(
            x=0.4, y=0.0, reference_frame=kitchen_lab.root
        ),
        obstacle_clearance=0.05,
    )

    with pytest.raises(NoPathToNavigationGoal):
        expand(action, robot_extensions(robot))
