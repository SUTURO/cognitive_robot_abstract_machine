"""
Finding where the robot can stand and put things down.
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from cramspeech.execution.free_poses import PlacingPoseFinder, StandingPoseFinder
from krrood_spatial_math.spatial_types import (
    Pose3Dimensional,
)
from krrood_spatial_math.spatial_types_2_dimensional import (
    Point2Dimensional,
    Pose2Dimensional,
)
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Cereal,
    LivingRoom,
    Milk,
    TrashCan,
)
from semantic_digital_twin.world import World


# %% standing
@pytest.fixture
def standing_poses(home_copy: World) -> StandingPoseFinder:
    """
    Finds where the robot of the home can stand.
    """
    [robot] = home_copy.get_semantic_annotations_by_type(semantic_annotation_type=HSRB)
    return StandingPoseFinder(robot=robot, clearance=0.1)


def is_clear_of_obstacles(
    *, pose: Pose2Dimensional, room: LivingRoom, finder: StandingPoseFinder
) -> bool:
    """
    :param pose: Where the robot is to stand.
    :param room: The room it is to stand in.
    :param finder: Knows the robot and its clearance.
    :return: Whether the base keeps the clearance there.
    """
    free_space = room.floor.navigable_space(robot=finder.robot, margin=finder.clearance)
    return free_space.is_free(
        point=Point2Dimensional.from_pose(
            pose=pose.pose, plane_frame=free_space.search_space.reference_frame
        )
    )


def test_robot_stands_beside_furniture_and_faces_it(
    home_copy: World, standing_poses: StandingPoseFinder
) -> None:
    """
    The coffee table is in the way of standing in its middle.
    """
    [room] = home_copy.get_semantic_annotations_by_type(
        semantic_annotation_type=LivingRoom
    )
    table = home_copy.get_semantic_annotation_by_name(name="coffee_table")
    middle = (
        table.bounding_box_collection_in_frame(reference_frame=home_copy.root)
        .bounding_box()
        .center
    )

    pose = standing_poses.find_facing_pose(location=table, floor=room.floor)

    to_middle = math.atan2(
        float(middle.y - pose.position.y), float(middle.x - pose.position.x)
    )
    assert is_clear_of_obstacles(pose=pose, room=room, finder=standing_poses)
    assert float(pose.yaw) == pytest.approx(to_middle)


def test_first_distance_with_space_in_front_of_a_person_is_taken(
    home_copy: World, standing_poses: StandingPoseFinder
) -> None:
    """
    At 20 m the robot would stand outside the house.
    """
    guest = home_copy.get_semantic_annotation_by_name(name="guest")

    pose = standing_poses.find_pose_in_front(person=guest, distances=(20.0, 1.5))
    no_pose = standing_poses.find_pose_in_front(person=guest, distances=(20.0,))

    guest_T_pose = home_copy.transform(
        spatial_object=pose.pose.to_coordinate_change(), target_frame=guest.root
    ).to_np()
    assert guest_T_pose[:2, 3] == pytest.approx([1.5, 0])
    assert guest_T_pose[0, 0] == pytest.approx(-1)
    assert no_pose is None


# %% placing
def test_object_is_put_on_a_free_spot_of_the_closest_surface(home_copy: World) -> None:
    """
    The robot stands beside the desk, where the cereal is.
    """
    [milk] = home_copy.get_semantic_annotations_by_type(semantic_annotation_type=Milk)
    desk, coffee_table = (
        home_copy.get_semantic_annotation_by_name(name=name)
        for name in ("desk", "coffee_table")
    )
    near = Pose3Dimensional.from_xyz_rpy(x=0.8, y=1.3, reference_frame=home_copy.root)
    finder = PlacingPoseFinder()

    pose = finder.find_pose_on_surfaces(
        item=milk, surfaces=[coffee_table, desk], near=near
    )

    box = desk.bounding_box_collection_in_frame(
        reference_frame=home_copy.root
    ).bounding_box()
    distances = [
        np.linalg.norm((pose.position - cereal.root.global_pose.position).to_np()[:2])
        for cereal in home_copy.get_semantic_annotations_by_type(
            semantic_annotation_type=Cereal
        )
    ]
    bottom = float(pose.z) + float(milk.root.combined_mesh.bounds[0][2])
    assert box.min_x < float(pose.x) < box.max_x - finder.edge_clearance
    assert box.min_y < float(pose.y) < box.max_y
    assert bottom == pytest.approx(box.max_z, abs=1e-3)
    assert min(distances) > 0.06 + finder.edge_clearance


def test_object_wider_than_the_surface_does_not_fit(home_copy: World) -> None:
    """
    The desk would have to stand on the coffee table.
    """
    desk, coffee_table = (
        home_copy.get_semantic_annotation_by_name(name=name)
        for name in ("desk", "coffee_table")
    )

    pose = PlacingPoseFinder().find_pose_on_surfaces(
        item=desk,
        surfaces=[coffee_table],
        near=Pose3Dimensional(reference_frame=home_copy.root),
    )

    assert pose is None


def test_object_is_let_go_above_the_middle_of_a_trash_can(home_copy: World) -> None:
    """
    The hand stays out of the trash can.
    """
    [milk] = home_copy.get_semantic_annotations_by_type(semantic_annotation_type=Milk)
    [trash_can] = home_copy.get_semantic_annotations_by_type(
        semantic_annotation_type=TrashCan
    )
    finder = PlacingPoseFinder()

    pose = finder.find_pose_above_trash_can(item=milk, trash_can=trash_can)

    box = trash_can.bounding_box_collection_in_frame(
        reference_frame=home_copy.root
    ).bounding_box()
    bottom = float(pose.z) + float(milk.root.combined_mesh.bounds[0][2])
    assert [float(pose.x), float(pose.y), bottom] == pytest.approx(
        [float(box.center.x), float(box.center.y), box.max_z + finder.rim_clearance]
    )
