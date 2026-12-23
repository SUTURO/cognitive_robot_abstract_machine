"""
Tests for planning a drive that leaves the floor it starts on.
"""

from __future__ import annotations

import numpy as np
import pytest

from coraplex.robot_plans.actions.core.exceptions import NoPathToNavigationGoal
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
from semantic_digital_twin.reasoning.queries import find_free_standing_pose
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.semantic_annotations import Bedroom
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


def test_drive_to_a_walled_in_goal_finds_no_path(kitchen_lab):
    """
    The base fits in the middle of the bedroom, but a closed ring of walls around it
    leaves no path there.
    """
    [robot] = kitchen_lab.get_semantic_annotations_by_type(
        semantic_annotation_type=HSRB
    )
    [bedroom] = kitchen_lab.get_semantic_annotations_by_type(
        semantic_annotation_type=Bedroom
    )
    goal = find_free_standing_pose(robot=robot, goal=bedroom)
    distance_to_wall = 0.7
    wall_length = 2 * distance_to_wall + 0.05
    beside = Scale(x=0.05, y=wall_length, z=1.0)
    across = Scale(x=wall_length, y=0.05, z=1.0)
    for name, x_offset, y_offset, scale in [
        ("front_wall", distance_to_wall, 0.0, beside),
        ("back_wall", -distance_to_wall, 0.0, beside),
        ("left_wall", 0.0, distance_to_wall, across),
        ("right_wall", 0.0, -distance_to_wall, across),
    ]:
        BodySpecification.box(
            name=name, scale=scale, color=Color(hue=0.0, saturation=1.0, value=1.0)
        ).spawn(
            world=kitchen_lab,
            parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=float(goal.x) + x_offset, y=float(goal.y) + y_offset, z=0.5
            ),
        )
    action = PathPlanningNavigateAction(planar_goal_pose=goal)

    with pytest.raises(NoPathToNavigationGoal) as raised:
        expand(action, robot_extensions(robot))

    assert raised.value.goal is goal
