"""
Annotates detected T-shirts with their keypoints, placed in the world on the table the
shirts lie on, or on the cloth hanging straight down past the table's edges.
"""

from __future__ import annotations

from dataclasses import replace
from timeit import default_timer

import cv2
import numpy as np
import numpy.typing as npt
import open3d
from py_trees.common import Status

from krrood.patterns.classproperty import classproperty
from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix, Point3
from robokudo import world
from robokudo.annotators.core import BaseAnnotator, ThreadedAnnotator
from robokudo.annotators.laundry.exceptions import SurfacePlaneMissing
from robokudo.annotators.laundry.tshirt_keypoint_estimator import (
    TShirtKeypointEstimator,
    TShirtKeypointPixels,
)
from robokudo.cas import CAS, CASViews
from robokudo.types.annotation import Plane, PlaneOutline
from robokudo.types.camera import CameraObservation
from robokudo.types.cv import Point2D, Rect
from robokudo.types.scene import ObjectHypothesis
from robokudo.types.tshirt_keypoints import (
    DetectedTShirtKeypoint,
    TShirtClassName,
    TShirtKeypointAnnotation,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import Table
from semantic_digital_twin.world_description.geometry import Color
from semantic_digital_twin.world_description.cloth import (
    TShirtKeypoint,
    TShirtKeypointPosition,
)

# %% annotator


class TShirtKeypointAnnotator(ThreadedAnnotator):
    """
    Annotates each T-shirt hypothesis with its keypoints, where the camera ray through
    each meets the surface under the T-shirt, or the cloth hanging straight down past
    the table's edges, and shows them in the color image and the point cloud.

    .. note::
       Lens distortion is ignored, and a part of the T-shirt held up, or hanging over
       an edge other than straight down, is placed where it is not.
    """

    class Descriptor(BaseAnnotator.Descriptor):
        """
        Descriptor for the TShirtKeypointAnnotator.
        """

        class Parameters:
            """
            Parameters for the TShirtKeypointAnnotator.
            """

            def __init__(self) -> None:
                """
                Set the default parameters.
                """
                self.cloth_thickness: float = 0.001
                """
                The thickness of the cloth in metres: how far above the surface plane,
                and out from the sides below its edges, the keypoints lie.
                """
                self.minimum_confidence: float = 0.3
                """
                The least confidence a keypoint needs to be annotated; keypoints hidden
                from the camera are estimated with a low confidence at a meaningless
                pixel.
                """

        parameters = Parameters()

    @classproperty
    def keypoint_marker_color(cls) -> Color:
        """
        The color the keypoints are marked in, in the image and in the point cloud.
        """
        return Color.from_rgba(red=1.0, green=0.0, blue=0.0)

    @classproperty
    def keypoint_marker_radius(cls) -> float:
        """
        The radius of the sphere marking a keypoint in the point cloud, in metres.
        """
        return 0.01

    def __init__(
        self,
        *,
        estimator: TShirtKeypointEstimator,
        name: str = "TShirtKeypointAnnotator",
        descriptor: TShirtKeypointAnnotator.Descriptor | None = None,
    ) -> None:
        """
        :param estimator: Estimates the keypoints' pixels in a T-shirt's region.
        :param name: The name of the behaviour.
        :param descriptor: The annotator's configuration.
        """
        super().__init__(name, descriptor)
        self.estimator = estimator
        """
        Estimates the keypoints' pixels in a T-shirt's region.
        """

    def compute(self) -> Status:
        """
        Annotate each T-shirt hypothesis with its keypoints.

        :raises SurfacePlaneMissing: If no plane was detected in the CAS.
        """
        start_timer = default_timer()
        cas = self.get_cas()
        planes = CAS.filter_by_type(Plane, cas.annotations)
        if len(planes) == 0:
            raise SurfacePlaneMissing()
        camera_observation = cas.require_camera_observation()
        color_image = cas.get(CASViews.COLOR_IMAGE)
        rgb_image = cv2.cvtColor(color_image, cv2.COLOR_BGR2RGB)
        visualization_image = color_image.copy()
        shown_keypoints = []
        for hypothesis in cas.filter_annotations_by_type(ObjectHypothesis):
            if not TShirtClassName.classifies(hypothesis=hypothesis):
                continue
            keypoints = self.detected_keypoints(
                estimate=self.estimator.estimate(
                    image=rgb_image, region=hypothesis.roi.roi
                ),
                surface=self.surface_below(
                    plane=planes[-1],
                    region=hypothesis.roi.roi,
                    camera_observation=camera_observation,
                ),
                camera_observation=camera_observation,
            )
            hypothesis.annotations.append(
                TShirtKeypointAnnotation(
                    source=self.get_class_name(), keypoints=keypoints
                )
            )
            self.draw_keypoints(image=visualization_image, keypoints=keypoints)
            shown_keypoints.extend(keypoints)
        self.get_annotator_output_struct().set_image(visualization_image)
        self.show_keypoints_in_cloud(
            cas=cas,
            keypoints=shown_keypoints,
            world_T_camera=camera_observation.world_T_camera_or_raise(),
        )
        self.feedback_message = f"Processing took {default_timer() - start_timer:.4f}s"
        return Status.SUCCESS

    def surface_below(
        self,
        *,
        plane: Plane,
        region: Rect,
        camera_observation: CameraObservation,
    ) -> Plane:
        """
        :param plane: The plane the T-shirt lies on, in the camera's optical frame.
        :param region: The color image region the T-shirt was detected in.
        :param camera_observation: The camera the color image was taken with.
        :return: The plane bounded by the top of the :class:`Table` under the region's
            center, or the unbounded plane if no table is under it.
        """
        world_T_camera = camera_observation.world_T_camera_or_raise()
        left, top, right, bottom = region.get_corner_points()
        center_direction = self.camera_ray_directions(
            pixels=np.array([[(left + right) / 2, (top + bottom) / 2]]),
            intrinsic_matrix=camera_observation.effective_camera_model.intrinsic_matrix,
        )[0]
        center = plane.point_on_ray(direction=center_direction, height=0.0)
        if center is None:
            return plane
        for table in world.world_instance().get_semantic_annotations_by_type(Table):
            outline = PlaneOutline.from_table_top(
                table=table, world_T_camera=world_T_camera
            )
            if outline.encloses(points=center[np.newaxis])[0]:
                return replace(plane, outline=outline)
        return plane

    def detected_keypoints(
        self,
        *,
        estimate: TShirtKeypointPixels,
        surface: Plane,
        camera_observation: CameraObservation,
    ) -> list[DetectedTShirtKeypoint]:
        """
        :param estimate: The estimated pixels of a T-shirt's keypoints.
        :param surface: The plane the T-shirt lies on, in the camera's optical frame.
        :param camera_observation: The camera the color image was taken with.
        :return: The keypoints confident enough, each placed in the world on the
            surface, or on the cloth hanging straight down past the surface's edges
            where its camera ray passes them, leaving out those whose ray meets neither.
        """
        parameters = self.descriptor.parameters
        world_T_camera = camera_observation.world_T_camera_or_raise()
        ray_directions = self.camera_ray_directions(
            pixels=estimate.pixels,
            intrinsic_matrix=camera_observation.effective_camera_model.intrinsic_matrix,
        )
        keypoints = []
        for keypoint, pixel, confidence, direction in zip(
            TShirtKeypoint, estimate.pixels, estimate.confidences, ray_directions
        ):
            if confidence < parameters.minimum_confidence:
                continue
            image_pixel = Point2D(x=round(pixel[0]), y=round(pixel[1]))
            camera_point = surface.point_on_ray(
                direction=direction, height=parameters.cloth_thickness
            )
            if camera_point is None:
                camera_point = surface.point_on_sides(
                    direction=direction, distance=parameters.cloth_thickness
                )
            if camera_point is None:
                continue
            world_point = world_T_camera.to_np() @ np.append(camera_point, 1.0)
            keypoints.append(
                DetectedTShirtKeypoint(
                    pixel=image_pixel,
                    position=TShirtKeypointPosition(
                        keypoint=keypoint,
                        point=Point3(
                            *world_point[:3],
                            reference_frame=world_T_camera.reference_frame,
                        ),
                        confidence=float(confidence),
                    ),
                )
            )
        return keypoints

    @staticmethod
    def camera_ray_directions(
        *, pixels: npt.NDArray[np.float64], intrinsic_matrix: npt.NDArray[np.float64]
    ) -> npt.NDArray[np.float64]:
        """
        :param pixels: The (x, y) of color image pixels, one pixel per row.
        :param intrinsic_matrix: The pinhole calibration matrix of the color image.
        :return: The direction of the camera ray through each pixel in the optical
            frame, one direction per row, scaled to a depth of one metre.
        """
        homogeneous_pixels = np.column_stack([pixels, np.ones(len(pixels))])
        return homogeneous_pixels @ np.linalg.inv(intrinsic_matrix).T

    def draw_keypoints(
        self, *, image: npt.NDArray[np.uint8], keypoints: list[DetectedTShirtKeypoint]
    ) -> None:
        """
        Draw each keypoint in :attr:`keypoint_marker_color`, with its index in
        :class:`TShirtKeypoint`.

        :param image: A color image in BGR channel order, drawn into.
        :param keypoints: The keypoints found in the image.
        """
        keypoint_indices = {
            keypoint: index for index, keypoint in enumerate(TShirtKeypoint)
        }
        red, green, blue = self.keypoint_marker_color.to_rgb()
        marker_bgr = tuple(
            round(channel * np.iinfo(np.uint8).max) for channel in (blue, green, red)
        )
        for detected in keypoints:
            center = (detected.pixel.x, detected.pixel.y)
            cv2.circle(image, center, 6, marker_bgr, -1)
            cv2.putText(
                image,
                str(keypoint_indices[detected.position.keypoint]),
                (center[0] + 7, center[1] - 5),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                marker_bgr,
                1,
            )

    def show_keypoints_in_cloud(
        self,
        *,
        cas: CAS,
        keypoints: list[DetectedTShirtKeypoint],
        world_T_camera: HomogeneousTransformationMatrix,
    ) -> None:
        """
        Show a sphere of :attr:`keypoint_marker_radius` in :attr:`keypoint_marker_color`
        at each keypoint, within the scene's point cloud if the CAS holds one.

        :param cas: The CAS that may hold the point cloud, in the optical frame.
        :param keypoints: The keypoints found in the frame.
        :param world_T_camera: The pose of the camera's optical frame in the world.
        """
        geometries = []
        if cas.contains(CASViews.CLOUD):
            geometries.append({"name": "Cloud", "geometry": cas.get(CASViews.CLOUD)})
        camera_T_world = np.linalg.inv(world_T_camera.to_np())
        for index, detected in enumerate(keypoints):
            sphere = open3d.geometry.TriangleMesh.create_sphere(
                radius=self.keypoint_marker_radius
            )
            sphere.translate((camera_T_world @ detected.position.point.to_np())[:3])
            sphere.paint_uniform_color(self.keypoint_marker_color.to_rgb())
            geometries.append(
                {
                    "name": f"Keypoint {index} {detected.position.keypoint.name}",
                    "geometry": sphere,
                }
            )
        self.get_annotator_output_struct().set_geometries(geometries)
