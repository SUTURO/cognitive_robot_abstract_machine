"""
Where the robot can stand and where it can put things down.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from krrood_spatial_math.spatial_types import Pose3Dimensional
from krrood_spatial_math.spatial_types_2_dimensional import (
    Point2Dimensional,
    Pose2Dimensional,
)
from semantic_digital_twin.reasoning.predicates import OverFloorPlan
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.semantic_annotations.mixins import (
    HasRootBody,
    HasSupportingSurface,
    IsGraspable,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Floor,
    Human,
    Room,
    TrashCan,
)


# %% standing
@dataclass(kw_only=True)
class StandingPoseFinder:
    """
    Finds poses at which the base of a robot stands clear of obstacles.
    """

    robot: AbstractRobot
    """
    The robot, which has a mobile base.
    """

    clearance: float
    """
    How far the base keeps from obstacles beyond its radius on its way, in meters.
    """

    additional_clearance: float = 0.05
    """
    How much further it keeps from them where it stands, in meters, so that a way with
    the clearance leads there.
    """

    def find_facing_pose(
        self, *, location: Room | HasRootBody, floor: Floor
    ) -> Pose2Dimensional:
        """
        :param location: A room or a piece of furniture.
        :param floor: The floor to stand on.
        :return: The pose closest to the middle of the location, facing the middle.
        """
        root = self.robot._world.root
        free_space = floor.navigable_space(
            robot=self.robot, margin=self.clearance + self.additional_clearance
        )
        middle = Point2Dimensional.from_point_3_dimensional(
            point=location.bounding_box_collection_in_frame(reference_frame=root)
            .bounding_box()
            .center,
            plane_frame=free_space.search_space.reference_frame,
        )
        point = free_space.nearest_free_point(point=middle)
        pose = Pose2Dimensional(
            point,
            yaw=math.atan2(float(middle.y - point.y), float(middle.x - point.x)),
        )
        return Pose2Dimensional.from_pose(pose=pose.pose, plane_frame=root)

    def find_pose_in_front(
        self, *, person: Human, distances: tuple[float, ...]
    ) -> Pose2Dimensional | None:
        """
        :param person: The person to face.
        :param distances: How far in front of the person the robot may stand, in meters,
            the best distance first.
        :return: The pose at the first of the distances at which the base fits.
        """
        world = self.robot._world
        poses = [
            world.transform(
                spatial_object=Pose3Dimensional.from_xyz_rpy(
                    x=distance, yaw=math.pi, reference_frame=person.root
                ),
                target_frame=world.root,
            )
            for distance in distances
        ]
        free_spaces = [
            floor.navigable_space(
                robot=self.robot, margin=self.clearance + self.additional_clearance
            )
            for floor in world.get_semantic_annotations_by_type(
                semantic_annotation_type=Floor
            )
            if any(OverFloorPlan(pose=pose, floor=floor.root)() for pose in poses)
        ]
        return next(
            (
                Pose2Dimensional.from_pose(pose=pose)
                for pose in poses
                if any(
                    free_space.is_free(
                        point=Point2Dimensional.from_pose(
                            pose=pose,
                            plane_frame=free_space.search_space.reference_frame,
                        )
                    )
                    for free_space in free_spaces
                )
            ),
            None,
        )


# %% placing
@dataclass(kw_only=True)
class PlacingPoseFinder:
    """
    Finds upright poses at which an object can be let go.
    """

    edge_clearance: float = 0.04
    """
    How far the object stays away from edges and other objects, in meters.
    """

    rim_clearance: float = 0.05
    """
    How far above the rim of a trash can the object is let go, in meters.
    """

    def find_pose_on_surfaces(
        self,
        *,
        item: IsGraspable,
        surfaces: list[HasSupportingSurface],
        near: Pose3Dimensional,
    ) -> Pose3Dimensional | None:
        """
        :param item: The object to put down.
        :param surfaces: The surfaces to choose from.
        :param near: Where the robot is.
        :return: The free pose closest to the robot, or nothing if the object fits on
            none of the surfaces.
        """
        poses = [
            self.find_pose_on_surface(item=item, surface=surface, near=near)
            for surface in surfaces
        ]
        return min(
            (pose for pose in poses if pose is not None),
            key=lambda pose: float(
                pose.position.euclidean_distance(other=near.position)
            ),
            default=None,
        )

    def find_pose_on_surface(
        self,
        *,
        item: IsGraspable,
        surface: HasSupportingSurface,
        near: Pose3Dimensional,
    ) -> Pose3Dimensional | None:
        """
        :param item: The object to put down.
        :param surface: The surface to put it on.
        :param near: Where the robot is.
        :return: The free pose on the surface closest to the robot, or nothing if the
            object does not fit.
        """
        world = surface._world
        mesh = item.root.combined_mesh
        radius = float(mesh.extents[:2].max()) / 2 + self.edge_clearance
        free_space = surface.planar_free_space(
            max_height=float(mesh.extents[2]), bloat_obstacles=radius
        )
        if free_space.graph.num_nodes() == 0:
            return None
        bounds = free_space.search_space.bounding_box().to_array_bounds()
        lower, upper = bounds.lower[:2] + radius, bounds.upper[:2] - radius
        frame = surface.supporting_surface
        wished = Point2Dimensional.from_pose(pose=near, plane_frame=frame).to_np()
        spot = free_space.nearest_free_point(
            point=Point2Dimensional(
                *np.clip(wished, lower, upper), reference_frame=frame
            )
        )
        if not np.all((lower <= spot.to_np()) & (spot.to_np() <= upper)):
            return None
        position = world.transform(
            spatial_object=spot.to_point_3_dimensional(), target_frame=world.root
        )
        return Pose3Dimensional.from_xyz_rpy(
            x=float(position.x),
            y=float(position.y),
            z=float(position.z) - float(mesh.bounds[0][2]),
            reference_frame=world.root,
        )

    def find_pose_above_trash_can(
        self, *, item: IsGraspable, trash_can: TrashCan
    ) -> Pose3Dimensional:
        """
        :param item: The object to throw away.
        :param trash_can: The trash can it falls into.
        :return: The pose of the object above the middle of the trash can.
        """
        world = trash_can._world
        rim = trash_can.bounding_box_collection_in_frame(
            reference_frame=world.root
        ).bounding_box()
        bottom = float(item.root.combined_mesh.bounds[0][2])
        return Pose3Dimensional.from_xyz_rpy(
            x=float(rim.center.x),
            y=float(rim.center.y),
            z=float(rim.max_z) + self.rim_clearance - bottom,
            reference_frame=world.root,
        )
