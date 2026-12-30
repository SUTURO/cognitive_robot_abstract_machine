"""
Finds where objects can be put down or let go.
"""

from __future__ import annotations

import itertools
from dataclasses import dataclass

import numpy as np
from krrood_spatial_math.spatial_types import Pose3Dimensional
from krrood_spatial_math.spatial_types_2_dimensional import Point2Dimensional
from semantic_digital_twin.world_description.geometry import CoordinateBounds
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from numpy.typing import NDArray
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

    minimum_spot_spacing: float = 0.3
    """
    How far apart the poses on one surface are at least, in meters.
    """

    def find_poses_on_surfaces(
        self,
        *,
        item: IsGraspable,
        surfaces: list[HasSupportingSurface],
        near: Pose3Dimensional,
    ) -> list[Pose3Dimensional]:
        """
        :param item: The object to put down.
        :param surfaces: The surfaces to choose from.
        :param near: Where the robot is.
        :return: Free poses on all of the surfaces, the closest to the robot first; none
            if the object fits nowhere.
        """
        poses = [
            pose
            for surface in surfaces
            for pose in self.find_poses_on_surface(
                item=item, surface=surface, near=near
            )
        ]
        return sorted(
            poses,
            key=lambda pose: float(
                pose.position.euclidean_distance(other=near.position)
            ),
        )

    def find_poses_on_surface(
        self,
        *,
        item: IsGraspable,
        surface: HasSupportingSurface,
        near: Pose3Dimensional,
    ) -> list[Pose3Dimensional]:
        """
        :param item: The object to put down.
        :param surface: The surface to put it on.
        :param near: Where the robot is.
        :return: The free pose on the surface closest to the robot, then others at least
            :attr:`minimum_spot_spacing` apart; none if the object does not fit.
        """
        world = surface._world
        mesh = item.root.combined_mesh
        radius = float(np.linalg.norm(mesh.extents[:2])) / 2 + self.edge_clearance
        free_space = surface.planar_free_space(
            max_height=float(mesh.extents[2]), bloat_obstacles=radius
        )
        edges = free_space.search_space.bounding_box().to_array_bounds()
        frame = surface.supporting_surface
        spots = self.find_free_spots(
            free_boxes=[box.to_array_bounds() for box in free_space.graph.nodes()],
            allowed_area=CoordinateBounds(
                lower=edges.lower[:2] + radius, upper=edges.upper[:2] - radius
            ),
            wished_spot=Point2Dimensional.from_pose(
                pose=near, plane_frame=frame
            ).to_np(),
        )
        positions = [
            world.transform(
                spatial_object=Point2Dimensional(
                    *spot, reference_frame=frame
                ).to_point_3_dimensional(),
                target_frame=world.root,
            )
            for spot in spots
        ]
        return [
            Pose3Dimensional.from_xyz_rpy(
                x=float(position.x),
                y=float(position.y),
                z=float(position.z) - float(mesh.bounds[0][2]),
                reference_frame=world.root,
            )
            for position in positions
        ]

    def find_free_spots(
        self,
        *,
        free_boxes: list[CoordinateBounds],
        allowed_area: CoordinateBounds,
        wished_spot: NDArray[np.float64],
    ) -> list[NDArray[np.float64]]:
        """
        :param free_boxes: Where the middle of an object keeps clear of other objects.
        :param allowed_area: Where it keeps clear of the edges.
        :param wished_spot: Where the object would go if everything was free.
        :return: The free spot closest to the wished one, then the next closest ones at
            least :attr:`minimum_spot_spacing` apart.
        """
        grid = itertools.product(
            *(
                np.arange(lower, upper, self.minimum_spot_spacing)
                for lower, upper in zip(allowed_area.lower, allowed_area.upper)
            )
        )
        candidate_spots = [wished_spot, *map(np.array, grid)]
        corners = [
            (
                np.maximum(box.lower, allowed_area.lower),
                np.minimum(box.upper, allowed_area.upper),
            )
            for box in free_boxes
        ]
        free_spots = [
            np.clip(candidate_spot, lower, upper)
            for lower, upper in corners
            if np.all(lower <= upper)
            for candidate_spot in candidate_spots
        ]
        spots = []
        for free_spot in sorted(
            free_spots, key=lambda spot: np.linalg.norm(spot - wished_spot)
        ):
            if all(
                np.linalg.norm(free_spot - spot) >= self.minimum_spot_spacing
                for spot in spots
            ):
                spots.append(free_spot)
        return spots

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
