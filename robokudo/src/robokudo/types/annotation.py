"""Annotation types for robokudo.

This module provides various annotation types used for object classification,
semantic information, location data, geometric shapes, and pose information.
All annotation types inherit from the base Annotation class.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np
import open3d as o3d
from semantic_digital_twin.world_description.geometry import (
    Box as SemDTBox,
)
from semantic_digital_twin.world_description.geometry import (
    Cylinder as SemDTCylinder,
)
from semantic_digital_twin.world_description.geometry import (
    Shape as SemDTShape,
)
from semantic_digital_twin.world_description.geometry import (
    Sphere as SemDTSphere,
)
from typing_extensions import TYPE_CHECKING, Any, Sequence

from robokudo.types.core import Annotation
from robokudo.types.cv import BoundingBox3D, KeyPoint, Points3D
from robokudo.types.tf import (
    Pose,
    Position,
    StampedPose,
    StampedPosition,
    StampedTransform,
)

if TYPE_CHECKING:
    import numpy.typing as npt
    from krrood_spatial_math.spatial_types import (
        HomogeneousTransformationMatrix3Dimensional,
    )
    from semantic_digital_twin.semantic_annotations.semantic_annotations import Table
    from semantic_digital_twin.world_description.world_entity import Region


@dataclass(kw_only=True)
class Classification(Annotation):
    """Classification annotation for objects.

    This class represents a classification result, including the type of classification
    (instance, class, or shape), the class name, confidence score, and class ID.
    """

    classification_type: str = ""
    """
    Type of classification (INSTANCE, CLASS, or SHAPE)
    """

    classname: str = ""
    """
    Name of the classified class
    """

    confidence: float = 0.0
    """
    Confidence score of the classification
    """

    class_id: int = 0
    """
    Numeric identifier for the class
    """


@dataclass(kw_only=True)
class SemanticColor(Annotation):
    """Semantic color annotation.

    This class represents semantic color information, including the color name
    and its ratio/proportion in the annotated object or region.
    """

    color: str = ""
    """
    Name of the color
    """

    ratio: float = 0.0
    """
    Proportion/ratio of this color in the object/region
    """


@dataclass(kw_only=True)
class LocationAnnotation(Annotation):
    """Location annotation for objects.

    This class represents a semantic location in the environment.
    """

    region: Region | None = None
    """
    Referenced semantic region
    """

    name: str = ""
    """
    Legacy fallback location name
    """


@dataclass(kw_only=True)
class PlaneOutline:
    """
    The rectangle a surface fills on its plane, such as a table top within its edges.
    """

    corners: npt.NDArray[np.float64]
    """
    The four corners of the rectangle in the frame of its plane's equation, in order
    around it, one (x, y, z) per row.
    """

    @classmethod
    def from_table_top(
        cls,
        *,
        table: Table,
        world_T_camera: HomogeneousTransformationMatrix3Dimensional,
    ) -> PlaneOutline:
        """
        :param table: A table in the world the camera is posed in.
        :param world_T_camera: The pose of the camera's optical frame in the world.
        :return: The top face of the box around the table's collision shapes, in the
            camera's optical frame.
        """
        bounds = (
            table.root.collision.bounding_box_collection_in_frame(
                reference_frame=table.root
            )
            .bounding_box()
            .to_array_bounds()
        )
        (left, back, _), (right, front, top) = bounds.lower, bounds.upper
        table_corners = np.array(
            [
                [left, back, top, 1.0],
                [right, back, top, 1.0],
                [right, front, top, 1.0],
                [left, front, top, 1.0],
            ]
        )
        camera_T_table = (
            np.linalg.inv(world_T_camera.to_np()) @ table.root.global_pose.to_np()
        )
        return cls(corners=(table_corners @ camera_T_table.T)[:, :3])

    def encloses(self, *, points: npt.NDArray[np.float64]) -> npt.NDArray[np.bool_]:
        """
        :param points: Points in the frame of the plane's equation, one (x, y, z) per
            row.
        :return: Whether each point lies within the rectangle, or above or below it
            along the plane's normal; points on its edges count as within.
        """
        edges = np.roll(self.corners, -1, axis=0) - self.corners
        normal = np.cross(edges[0], edges[1])
        offsets = points[:, np.newaxis, :] - self.corners[np.newaxis, :, :]
        sides = np.cross(edges[np.newaxis], offsets) @ normal
        return (sides >= 0.0).all(axis=1) | (sides <= 0.0).all(axis=1)


@dataclass(kw_only=True)
class Plane(Annotation):
    """
    A plane detected in 3D space, with the points measured on it.
    """

    model: list[float] = field(default_factory=list)
    """
    4-dimensional plane equation parameters [a, b, c, d] for ax + by + cz + d = 0
    """

    inliers: list[int] = field(default_factory=list)
    """
    List of pointcloud indices that belong to this plane
    """

    outline: PlaneOutline | None = None
    """
    The rectangle the surface fills on the plane, or ``None`` if the plane is taken to
    extend without end.
    """

    def heights(self, *, points: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
        """
        :param points: Points in the frame of the plane's equation, one (x, y, z) per
            row.
        :return: The distance of each point from the plane, positive on the side the
            frame's origin lies on.
        """
        normal = np.asarray(self.model[:3], dtype=np.float64)
        offset = self.model[3]
        return (points @ normal + offset) / np.linalg.norm(normal) * np.sign(offset)

    def point_on_ray(
        self, *, direction: npt.NDArray[np.float64], height: float
    ) -> npt.NDArray[np.float64] | None:
        """
        :param direction: The direction of a ray from the origin of the plane's frame.
        :param height: A height above the plane, on the side the origin lies on.
        :return: The point of the ray at that height, or ``None`` if the ray never comes
            down to it or comes down to it beyond the plane's :attr:`outline`.
        """
        origin_height, direction_height = self.heights(
            points=np.vstack([np.zeros(3), direction])
        )
        descent = origin_height - direction_height
        if descent <= 0.0 or height >= origin_height:
            return None
        point = direction * (origin_height - height) / descent
        if (
            self.outline is not None
            and not self.outline.encloses(points=point[np.newaxis])[0]
        ):
            return None
        return point

    def point_on_sides(
        self, *, direction: npt.NDArray[np.float64], distance: float
    ) -> npt.NDArray[np.float64] | None:
        """
        :param direction: The direction of a ray from the origin of the plane's frame.
        :param distance: How far out from the edges of the plane's :attr:`outline`
            the sides stand.
        :return: The nearest point where the ray meets the outer face of one of the
            sides standing at right angles to the plane below the outline's edges, or
            ``None`` if it meets none or the plane has no outline.
        """
        if self.outline is None:
            return None
        normal = np.asarray(self.model[:3], dtype=np.float64)
        up = normal / np.linalg.norm(normal) * np.sign(self.model[3])
        corners = self.outline.corners
        edges = np.roll(corners, -1, axis=0) - corners
        edges -= np.outer(edges @ up, up)
        outward = np.cross(edges, up)
        outward /= np.linalg.norm(outward, axis=1, keepdims=True)
        outward *= np.sign(((corners - corners.mean(axis=0)) * outward).sum(axis=1))[
            :, np.newaxis
        ]
        facing = outward @ direction < 0.0
        corners, edges, outward = corners[facing], edges[facing], outward[facing]
        ray_lengths = ((corners * outward).sum(axis=1) + distance) / (
            outward @ direction
        )
        points = ray_lengths[:, np.newaxis] * direction
        along_edges = ((points - corners) * edges).sum(axis=1) / (edges * edges).sum(
            axis=1
        )
        on_sides = (
            (ray_lengths > 0.0)
            & (along_edges >= 0.0)
            & (along_edges <= 1.0)
            & (self.heights(points=points) <= 0.0)
        )
        if not on_sides.any():
            return None
        return points[on_sides][np.argmin(ray_lengths[on_sides])]


@dataclass(kw_only=True)
class Shape(Annotation):
    """Base class for shape annotations.

    This class stores a SemDT geometry shape and inlier point indices.
    """

    inliers: list[int] = field(default_factory=list)
    """
    List of pointcloud indices that belong to this shape
    """

    geometry: SemDTShape = field(default_factory=SemDTBox)
    """
    SemDT geometry shape represented by this annotation
    """

    @property
    def shape_name(self) -> str:
        """Return the semantic name of the stored shape."""
        return self.geometry.__class__.__name__


@dataclass(kw_only=True)
class Cuboid(Shape):
    """Cuboid shape annotation.

    This class represents a cuboid shape as a SemDT box geometry.
    """

    geometry: SemDTBox = field(default_factory=SemDTBox)
    """
    SemDT box geometry represented by this annotation
    """


@dataclass(kw_only=True)
class Sphere(Shape):
    """Sphere shape annotation.

    This class represents a sphere shape as a SemDT sphere geometry.
    """

    geometry: SemDTSphere = field(default_factory=SemDTSphere)
    """
    SemDT sphere geometry represented by this annotation
    """


@dataclass(kw_only=True)
class Cylinder(Shape):
    """Cylinder shape annotation.

    This class represents a cylinder shape as a SemDT cylinder geometry.
    """

    geometry: SemDTCylinder = field(default_factory=SemDTCylinder)
    """
    SemDT cylinder geometry represented by this annotation
    """


@dataclass(kw_only=True)
class ColorHistogram(Annotation):
    """Color histogram annotation.

    This class usually represents a 2D color histogram, typically containing hue and
    saturation information.
    """

    hist: npt.NDArray | None = None
    """
    2D histogram array
    """

    normalized: bool = False
    """
    Whether the histogram is normalized
    """


@dataclass(kw_only=True)
class PoseAnnotation(Pose, Annotation):
    """Pose annotation combining transform and annotation functionality.

    This class inherits from both Pose and Annotation to provide pose information
    as an annotation type.
    """

    ...


@dataclass(kw_only=True)
class PositionAnnotation(Position, Annotation):
    """Position annotation combining position and annotation functionality.

    This class inherits from both Position and Annotation to provide position
    information as an annotation type.
    """

    ...


@dataclass(kw_only=True)
class StampedPoseAnnotation(StampedPose, Annotation):
    """Timestamped pose annotation.

    This class combines timestamped pose information with annotation functionality.
    """

    ...


@dataclass(kw_only=True)
class StampedPositionAnnotation(StampedPosition, Annotation):
    """Timestamped position annotation.

    This class combines timestamped position information with annotation functionality.
    """

    ...


@dataclass(kw_only=True)
class StampedTransformAnnotation(StampedTransform, Annotation):
    """Timestamped transform annotation.

    This class combines timestamped transform information with annotation functionality.
    """

    ...


@dataclass(kw_only=True)
class Encoding(Annotation):
    """An abstract Encoding Type.

    This class represents various types of encodings such as feature vectors,
    latent space representations, or other variables.
    """

    encoding: Any = None
    """
    The encoded representation
    """


@dataclass(kw_only=True)
class BoundingBox3DAnnotation(BoundingBox3D, Annotation):
    """3D bounding box annotation.

    This class combines 3D bounding box functionality with annotation capabilities.
    """

    ...


@dataclass(kw_only=True)
class CloudAnnotation(Points3D, Annotation):
    """Point cloud annotation.

    This class combines 3D point cloud functionality with annotation capabilities.
    """

    ...


@dataclass(kw_only=True)
class SpatiallyNearestAnnotation(Annotation):
    """
    Annotation to describe the spatially nearest object to the camera.
    Supposed to be unique for an amount of objects or humans.
    """

    ...


@dataclass(kw_only=True)
class TextAnnotation(Annotation):
    """Text annotation."""

    text: str = ""
    """
    Text content of the annotation
    """


@dataclass(kw_only=True)
class SIFTAnnotation(Annotation):
    """SIFT feature annotation."""

    keypoints: list[KeyPoint] = field(default_factory=list)
    """The SIFT keypoints."""

    descriptors: Sequence[npt.NDArray[np.float32]] = field(default_factory=list)
    """The SIFT descriptors."""

    @classmethod
    def from_cv2(
        cls,
        *,
        keypoints: Sequence[cv2.KeyPoint],
        descriptors: Sequence[npt.NDArray[np.float32]],
    ) -> SIFTAnnotation:
        """
        :param keypoints: Keypoints OpenCV's SIFT detector found.
        :param descriptors: The SIFT descriptor of each keypoint, in the same order.
        :return: The annotation holding both.
        """
        return cls(
            keypoints=[KeyPoint.from_cv(keypoint=k) for k in keypoints],
            descriptors=descriptors,
        )

    def cv2_keypoints(self) -> list[cv2.KeyPoint]:
        return [KeyPoint.to_cv(k) for k in self.keypoints]


@dataclass(kw_only=True)
class TSDFAnnotation(Annotation):
    """A TSDF Volume annotation."""

    volume: o3d.pipelines.integration.ScalableTSDFVolume | None = None
    """The Open3D TSDF Volume object."""

    transform: npt.NDArray[np.float64] | None = None
    """The transform from the reference frame to the object frame."""

    def get_coordinate_frame(self) -> o3d.geometry.TriangleMesh:
        """Get the coordinate frame of the TSDF volume."""
        frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.25)
        frame.transform(self.transform)
        return frame

    def get_mesh(self) -> o3d.geometry.TriangleMesh:
        """Get the mesh representation of the TSDF volume."""
        mesh = self.volume.extract_triangle_mesh()
        mesh.transform(self.transform)
        return mesh

    def get_point_cloud(self) -> o3d.geometry.PointCloud:
        """Get the point cloud representation of the TSDF volume."""
        pcd = self.volume.extract_point_cloud()
        pcd.transform(self.transform)
        return pcd

    def get_voxel_point_cloud(self) -> o3d.geometry.PointCloud:
        """Get the voxel point cloud representation of the TSDF volume."""
        pcd = self.volume.extract_voxel_point_cloud()
        pcd.transform(self.transform)
        return pcd
