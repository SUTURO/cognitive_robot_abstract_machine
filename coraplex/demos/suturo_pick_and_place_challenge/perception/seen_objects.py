"""
The objects RoboKudo answers a query with, each with its pose in a frame of the world.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from coraplex.perception import RoboKudoQuerying
from krrood_spatial_math.spatial_types import Pose3Dimensional
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from robokudo_msgs.msg import ObjectDesignator
    from semantic_digital_twin.world import World
    from semantic_digital_twin.world_description.world_entity import (
        KinematicStructureEntity,
    )

# %% an object RoboKudo posed


@dataclass(kw_only=True)
class SeenObjectPose:
    """
    An object RoboKudo answered with, and where it stands relative to the robot's base.
    """

    class_name: str
    """
    The class the YOLO model detects the object as.
    """

    robot_T_object: Pose3Dimensional
    """
    The pose of the object in the frame of the robot's base.
    """

    @classmethod
    def from_designators(
        cls,
        *,
        world: World,
        designators: list[ObjectDesignator],
        robot_base: KinematicStructureEntity,
    ) -> list[SeenObjectPose]:
        """
        :param world: The world the poses RoboKudo answers with are resolved in.
        :param designators: What RoboKudo answered with.
        :param robot_base: The root of the robot, whose frame the poses are given in.
        :return: The objects of ``designators``, each with the first pose RoboKudo
            answers it with, which FoundationPose estimates for a textured object;
            objects without a pose are left out.
        """
        return [
            cls(
                class_name=designator.type,
                robot_T_object=world.transform(
                    spatial_object=RoboKudoQuerying.pose_in(
                        world=world, pose_stamped=designator.pose[0]
                    ),
                    target_frame=robot_base,
                ),
            )
            for designator in designators
            if designator.pose
        ]

    @staticmethod
    def sort_from_left(
        *, seen_object_poses: list[SeenObjectPose]
    ) -> list[SeenObjectPose]:
        """
        :param seen_object_poses: Objects RoboKudo posed.
        :return: ``seen_object_poses`` from left to right, as the robot sees them.
        """
        return sorted(
            seen_object_poses,
            key=lambda seen_object_pose: float(seen_object_pose.robot_T_object.y),
            reverse=True,
        )

    def compute_upright_pose(self, *, origin_height: float) -> Pose3Dimensional:
        """
        :param origin_height: How high above the robot's base the object's origin lies,
            in meters.
        :return: The pose of the object standing upright where it was seen, turned only
            about the vertical, in the frame of the robot's base.
        """
        robot_V_object_x = self.robot_T_object.rotation_matrix.x_vector().to_np()
        return Pose3Dimensional.from_xyz_rpy(
            x=self.robot_T_object.x,
            y=self.robot_T_object.y,
            z=origin_height,
            yaw=np.arctan2(robot_V_object_x[1], robot_V_object_x[0]),
            reference_frame=self.robot_T_object.reference_frame,
        )
