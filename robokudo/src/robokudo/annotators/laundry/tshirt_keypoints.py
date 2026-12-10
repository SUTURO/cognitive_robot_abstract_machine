"""
Annotates detected T-shirts with their keypoints, placed in the world on the surface the
shirts lie on.
"""

from __future__ import annotations

from timeit import default_timer

import cv2
import numpy as np
import numpy.typing as npt
from py_trees.common import Status

from krrood_spatial_math.spatial_types import Point3
from robokudo.annotators.core import BaseAnnotator, ThreadedAnnotator
from robokudo.annotators.laundry.exceptions import SurfacePlaneMissing
from robokudo.annotators.laundry.tshirt_keypoint_estimator import (
    TShirtKeypointEstimator,
    TShirtKeypointPixels,
)
from robokudo.cas import CAS, CASViews
from robokudo.types.annotation import Plane
from robokudo.types.camera import CameraObservation
from robokudo.types.cv import Point2D
from robokudo.types.scene import ObjectHypothesis
from robokudo.types.tshirt_keypoints import (
    DetectedTShirtKeypoint,
    TShirtClassName,
    TShirtKeypointAnnotation,
)
from semantic_digital_twin.world_description.cloth import (
    TShirtKeypoint,
    TShirtKeypointPosition,
)

# %% annotator


class TShirtKeypointAnnotator(ThreadedAnnotator):
    """
    Annotates each hypothesis classified as a T-shirt with the keypoints the estimator
    finds in its region, each placed where the camera ray through its pixel meets the
    detected surface plane, raised by the cloth's thickness.

    .. note::
       Lens distortion is ignored, and every keypoint is taken to lie on the surface,
       which a part hanging over the surface's edge or held up does not.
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
                self.height_above_surface: float = 0.001
                """
                How far above the surface plane the keypoints lie, in metres: the
                thickness of the cloth.
                """
                self.minimum_confidence: float = 0.3
                """
                The least confidence a keypoint needs to be annotated; keypoints hidden
                from the camera are estimated with a low confidence at a meaningless
                pixel.
                """

        parameters = Parameters()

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
        for hypothesis in cas.filter_annotations_by_type(ObjectHypothesis):
            if not TShirtClassName.classifies(hypothesis=hypothesis):
                continue
            keypoints = self.detected_keypoints(
                estimate=self.estimator.estimate(
                    image=rgb_image, region=hypothesis.roi.roi
                ),
                surface=planes[-1],
                camera_observation=camera_observation,
            )
            hypothesis.annotations.append(
                TShirtKeypointAnnotation(
                    source=self.get_class_name(), keypoints=keypoints
                )
            )
            self.draw_keypoints(image=visualization_image, keypoints=keypoints)
        self.get_annotator_output_struct().set_image(visualization_image)
        self.feedback_message = f"Processing took {default_timer() - start_timer:.4f}s"
        return Status.SUCCESS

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
            surface, leaving out those whose camera ray does not meet it.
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
            camera_point = surface.point_on_ray(
                direction=direction, height=parameters.height_above_surface
            )
            if camera_point is None:
                continue
            world_point = world_T_camera.to_np() @ np.append(camera_point, 1.0)
            keypoints.append(
                DetectedTShirtKeypoint(
                    pixel=Point2D(x=round(pixel[0]), y=round(pixel[1])),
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

    @staticmethod
    def draw_keypoints(
        *, image: npt.NDArray[np.uint8], keypoints: list[DetectedTShirtKeypoint]
    ) -> None:
        """
        Draw each keypoint with its index in :class:`TShirtKeypoint`.

        :param image: A color image in BGR channel order, drawn into.
        :param keypoints: The keypoints found in the image.
        """
        keypoint_indices = {
            keypoint: index for index, keypoint in enumerate(TShirtKeypoint)
        }
        red = (0, 0, 255)
        for detected in keypoints:
            center = (detected.pixel.x, detected.pixel.y)
            cv2.circle(image, center, 6, red, -1)
            cv2.putText(
                image,
                str(keypoint_indices[detected.position.keypoint]),
                (center[0] + 7, center[1] - 5),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                red,
                1,
            )
