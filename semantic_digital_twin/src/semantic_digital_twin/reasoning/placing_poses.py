"""
Finds where objects can be put down or let go.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from krrood_spatial_math.spatial_types import Pose3Dimensional
from krrood_spatial_math.spatial_types_2_dimensional import Point2Dimensional
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from semantic_digital_twin.semantic_annotations.mixins import (
        HasSupportingSurface,
        IsGraspable,
    )
    from semantic_digital_twin.semantic_annotations.semantic_annotations import (
        TrashCan,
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
        radius = float(np.linalg.norm(mesh.extents[:2])) / 2 + self.edge_clearance
        free_space = surface.planar_free_space(
            max_height=float(mesh.extents[2]), bloat_obstacles=radius
        )
        edges = free_space.search_space.bounding_box().to_array_bounds()
        frame = surface.supporting_surface
        wished = Point2Dimensional.from_pose(pose=near, plane_frame=frame).to_np()
        free_boxes = [box.to_array_bounds() for box in free_space.graph.nodes()]
        corners = [
            (
                np.maximum(box.lower, edges.lower[:2] + radius),
                np.minimum(box.upper, edges.upper[:2] - radius),
            )
            for box in free_boxes
        ]
        spots = [
            np.clip(wished, lower, upper)
            for lower, upper in corners
            if np.all(lower <= upper)
        ]
        if not spots:
            return None
        spot = min(spots, key=lambda spot: np.linalg.norm(spot - wished))
        position = world.transform(
            spatial_object=Point2Dimensional(
                *spot, reference_frame=frame
            ).to_point_3_dimensional(),
            target_frame=world.root,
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
