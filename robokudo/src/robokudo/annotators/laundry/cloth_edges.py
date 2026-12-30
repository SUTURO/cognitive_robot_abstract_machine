"""
Annotates T-shirts lying on a surface with the straight edges of their outline, for a
gripper to take them by after a fold.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np
import numpy.typing as npt
from krrood.patterns.classproperty import classproperty
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Point3Dimensional,
    Vector3Dimensional,
)
from py_trees.common import Status
from semantic_digital_twin.datastructures.camera_resolution import CameraResolution
from krrood_image.color import Color

from robokudo.annotators.core import BaseAnnotator
from robokudo.annotators.laundry.cloth_edge_finder import ClothEdgeFinder, SurfaceEdge
from robokudo.annotators.laundry.exceptions import ClothMaskMissing
from robokudo.cas import CAS, CASViews
from robokudo.datastructures.annotator_descriptor import AnnotatorDescriptor
from robokudo.datastructures.annotator_parameters import AnnotatorParameters
from robokudo.exceptions import PlaneModelMissing
from robokudo.types.annotation import Plane
from robokudo.types.camera import RegisteredDepthImage
from robokudo.types.cloth_edges import ClothEdge, ClothEdgeAnnotation
from robokudo.types.scene import ObjectHypothesis
from robokudo.types.tshirt_keypoints import TShirtClassName

# %% configuration


@dataclass(kw_only=True)
class ClothEdgeParameters(AnnotatorParameters):
    """
    Parameters for the ClothEdgeAnnotator.
    """

    edge_finder: ClothEdgeFinder = field(default_factory=ClothEdgeFinder)
    """
    Splits the outline of a cloth into straight edges.
    """

    occluder_distance: float = 0.05
    """
    How much nearer to the camera than the cloth beside it something has to be to count
    as hiding the cloth, in metres.
    """

    occluder_search_width: int = 5
    """
    The width in color image pixels of the neighbourhood of a cloth's pixel that is
    searched for something hiding the cloth.
    """


@dataclass(kw_only=True)
class ClothEdgeDescriptor(AnnotatorDescriptor[ClothEdgeParameters]):
    """
    Declarative configuration of :class:`ClothEdgeAnnotator`.
    """

    parameters: ClothEdgeParameters = field(
        default_factory=ClothEdgeParameters.from_defaults
    )
    """
    Effective settings initialized from application and annotator defaults.
    """


# %% annotator


@dataclass(kw_only=True, eq=False)
class ClothEdgeAnnotator(BaseAnnotator[ClothEdgeDescriptor]):
    """
    Annotates each segmented T-shirt hypothesis with the straight edges of its outline
    on the surface it lies on, and draws them into the color image.

    .. note::
       Lens distortion is ignored.
    """

    @classproperty
    def visible_edge_color(cls) -> Color:
        """
        The color the visible edges and their grasp points are drawn in.
        """
        return Color.from_red_green_blue(red=0.0, green=1.0, blue=0.0)

    @classproperty
    def hidden_edge_color(cls) -> Color:
        """
        The color the hidden edges are drawn in.
        """
        return Color.from_red_green_blue(red=1.0, green=0.0, blue=1.0)

    def update(self) -> Status:
        """
        Annotate each T-shirt hypothesis with its edges.

        :raises PlaneModelMissing: If no plane was detected in the CAS.
        :raises ClothMaskMissing: If a T-shirt was detected but not segmented.
        """
        cas = self.get_cas()
        planes = CAS.filter_by_type(type_to_include=Plane, input_list=cas.annotations)
        if len(planes) == 0:
            raise PlaneModelMissing(context="cloth edge detection")
        depth = RegisteredDepthImage.from_cas(cas=cas)
        camera_T_surface = self.surface_frame(plane=planes[-1])
        visualization_image = cas.get_copy(view_name=CASViews.COLOR_IMAGE)
        for hypothesis in cas.filter_annotations_by_type(
            type_to_include=ObjectHypothesis
        ):
            if not TShirtClassName.classifies(hypothesis=hypothesis):
                continue
            annotation = self.edge_annotation(
                hypothesis=hypothesis,
                depth=depth,
                camera_T_surface=camera_T_surface,
                image_shape=visualization_image.shape[:2],
            )
            hypothesis.annotations.append(annotation)
            self.draw_edges(
                image=visualization_image, edges=annotation.edges, depth=depth
            )
        self.get_annotator_output_struct().set_image(img=visualization_image)
        return Status.SUCCESS

    @staticmethod
    def surface_frame(*, plane: Plane) -> npt.NDArray[np.float64]:
        """
        :param plane: The plane a cloth lies on, in the camera's optical frame.
        :return: The pose in the optical frame of a frame on the plane, whose z-axis
            points up from it and whose x-axis runs along the image's horizontal axis.
        """
        normal = np.asarray(plane.model[:3], dtype=np.float64)
        offset = plane.model[3] / np.linalg.norm(normal)
        normal = normal / np.linalg.norm(normal)
        up = normal * np.sign(offset)
        horizontal = np.array([1.0, 0.0, 0.0]) - up[0] * up
        horizontal /= np.linalg.norm(horizontal)
        camera_T_surface = np.eye(4)
        camera_T_surface[:3, 0] = horizontal
        camera_T_surface[:3, 1] = np.cross(up, horizontal)
        camera_T_surface[:3, 2] = up
        camera_T_surface[:3, 3] = -offset * normal
        return camera_T_surface

    def edge_annotation(
        self,
        *,
        hypothesis: ObjectHypothesis,
        depth: RegisteredDepthImage,
        camera_T_surface: npt.NDArray[np.float64],
        image_shape: tuple[int, int],
    ) -> ClothEdgeAnnotation:
        """
        :param hypothesis: A T-shirt hypothesis.
        :param depth: The depth image of the same frame.
        :param camera_T_surface: The pose of the surface's frame in the optical frame.
        :param image_shape: The height and width of the color image.
        :return: The T-shirt's edges in the world.
        :raises ClothMaskMissing: If the T-shirt was not segmented.
        """
        if hypothesis.roi.mask is None:
            raise ClothMaskMissing(annotator_name=hypothesis.source)
        height, width = image_shape
        cloth = (
            hypothesis.roi.place_mask(
                image_resolution=CameraResolution(width=width, height=height)
            )
            > 0
        )
        rows, columns = np.nonzero(cloth)
        points = depth.camera_points(color_pixels=np.column_stack([columns, rows]))
        hidden = self.is_beside_occluder(cloth=cloth, depth=depth)[rows, columns]
        measured = ~np.isnan(points[:, 2])
        surface_T_camera = np.linalg.inv(camera_T_surface)
        surface_points = (
            points[measured] @ surface_T_camera[:3, :3].T + surface_T_camera[:3, 3]
        )
        hidden_outline = surface_points[hidden[measured]]
        outline = self.descriptor.parameters.edge_finder.find_edges(
            points=surface_points, hidden_outline=hidden_outline
        )
        world_T_surface = depth.world_T_camera.to_np() @ camera_T_surface
        return ClothEdgeAnnotation(
            source=self.get_class_name(),
            edges=[
                self.edge_in_world(
                    edge=edge,
                    world_T_surface=world_T_surface,
                    world_T_camera=depth.world_T_camera,
                )
                for edge in outline.edges
            ],
            outline=np.column_stack([outline.points, np.zeros(len(outline.points))])
            @ world_T_surface[:3, :3].T
            + world_T_surface[:3, 3],
            hidden_outline=hidden_outline @ world_T_surface[:3, :3].T
            + world_T_surface[:3, 3],
        )

    def is_beside_occluder(
        self, *, cloth: npt.NDArray[np.bool_], depth: RegisteredDepthImage
    ) -> npt.NDArray[np.bool_]:
        """
        :param cloth: Which color image pixels show the cloth.
        :param depth: The depth image of the same frame.
        :return: Which of the cloth's pixels lie beside something in front of the cloth.
        """
        parameters = self.descriptor.parameters
        height, width = cloth.shape
        color_columns, color_rows = np.meshgrid(np.arange(width), np.arange(height))
        distances = depth.camera_points(
            color_pixels=np.column_stack([color_columns.ravel(), color_rows.ravel()])
        )[:, 2].reshape(height, width)
        beside_cloth = np.where(cloth | np.isnan(distances), np.inf, distances)
        nearest_beside = cv2.erode(
            beside_cloth,
            np.ones((parameters.occluder_search_width,) * 2, dtype=np.uint8),
        )
        return cloth & (nearest_beside < distances - parameters.occluder_distance)

    @staticmethod
    def edge_in_world(
        *,
        edge: SurfaceEdge,
        world_T_surface: npt.NDArray[np.float64],
        world_T_camera: HomogeneousTransformationMatrix3Dimensional,
    ) -> ClothEdge:
        """
        :param edge: An edge on the surface.
        :param world_T_surface: The pose of the surface's frame in the world.
        :param world_T_camera: The pose of the camera, which names the world's frame.
        :return: The edge in the world.
        """
        frame = world_T_camera.reference_frame
        start, end, grasp_point = (
            Point3Dimensional(
                *(world_T_surface @ np.array([*point, 0.0, 1.0]))[:3],
                reference_frame=frame,
            )
            for point in (edge.start, edge.end, edge.grasp_point)
        )
        return ClothEdge(
            start=start,
            end=end,
            outward=Vector3Dimensional(
                *(world_T_surface[:3, :3] @ np.array([*edge.outward, 0.0])),
                reference_frame=frame,
            ),
            grasp_point=grasp_point,
            thickness=edge.thickness,
            is_hidden=edge.is_hidden,
        )

    def draw_edges(
        self,
        *,
        image: npt.NDArray[np.uint8],
        edges: list[ClothEdge],
        depth: RegisteredDepthImage,
    ) -> None:
        """
        Draw each edge as a line, and the grasp point of each visible one as a dot.

        :param image: The color image in BGR channel order, drawn into.
        :param edges: The edges found in the image.
        :param depth: The depth image of the same frame.
        """
        for edge in edges:
            red, green, blue = (
                self.hidden_edge_color if edge.is_hidden else self.visible_edge_color
            ).to_red_green_blue()
            color = tuple(
                round(channel * np.iinfo(np.uint8).max)
                for channel in (blue, green, red)
            )
            start, end, grasp_point = (
                self.color_pixel(point=point, depth=depth)
                for point in (edge.start, edge.end, edge.grasp_point)
            )
            cv2.line(image, start, end, color, 2)
            if not edge.is_hidden:
                cv2.circle(image, grasp_point, 5, color, -1)

    @staticmethod
    def color_pixel(
        *, point: Point3Dimensional, depth: RegisteredDepthImage
    ) -> tuple[int, int]:
        """
        :param point: A point in the world, in front of the camera.
        :param depth: The depth image whose camera sees the point.
        :return: The (x, y) of the color image pixel the point is seen at.
        """
        x, y, z = (np.linalg.inv(depth.world_T_camera.to_np()) @ point.to_np())[:3]
        camera_model = depth.camera_model
        ratio = depth.color_to_depth_ratio
        column = camera_model.focal_length_x * x / z + float(
            camera_model.principal_point.x
        )
        row = camera_model.focal_length_y * y / z + float(
            camera_model.principal_point.y
        )
        return round(column / ratio.horizontal), round(row / ratio.vertical)
