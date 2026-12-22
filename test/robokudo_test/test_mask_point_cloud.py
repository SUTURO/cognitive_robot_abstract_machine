"""
Tests for the point clouds built from the masks of object hypotheses.
"""

from __future__ import annotations

# %% imports
import numpy
import open3d
import pytest
from py_trees.common import Status

from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from krrood_spatial_math.spatial_types_2_dimensional import Point2Dimensional
from robokudo.annotators.mask_point_cloud import MaskPointCloudAnnotator
from robokudo.cas import CASViews
from robokudo.pipeline import Pipeline
from robokudo.types.camera import CameraObservation
from robokudo.types.cv import ColorToDepthRatio
from robokudo.types.scene import ObjectHypothesis
from semantic_digital_twin.datastructures.camera_model import PinholeCameraModel
from semantic_digital_twin.datastructures.camera_resolution import CameraResolution
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.robots.robot_parts import Camera
from semantic_digital_twin.world_description.world_entity import Body

# %% a camera whose depth image has half the color resolution


@pytest.fixture
def annotator_on_half_resolution_depth() -> MaskPointCloudAnnotator:
    """
    An annotator in a pipeline whose 4 by 4 depth image, half the 8 by 8 color image,
    measures one meter at every pixel.
    """
    annotator = MaskPointCloudAnnotator()
    pipeline = Pipeline("MaskPointCloud")
    pipeline.add_child(child=annotator)
    cas = annotator.get_cas()
    cas.set(view_name=CASViews.COLOR_IMAGE, value=numpy.zeros((8, 8, 3), dtype=numpy.uint8))
    cas.set(view_name=CASViews.DEPTH_IMAGE, value=numpy.full((4, 4), 1000, dtype=numpy.uint16))
    cas.set(
        view_name=CASViews.COLOR_TO_DEPTH_RATIO, value=ColorToDepthRatio(horizontal=0.5, vertical=0.5)
    )
    camera_model = PinholeCameraModel(
        image_resolution=CameraResolution(width=8, height=8),
        focal_length_x=8.0,
        focal_length_y=8.0,
        principal_point=Point2Dimensional(x=4.0, y=4.0),
    )
    camera = Camera(
        name=PrefixedName(name="camera"),
        root=Body(name=PrefixedName(name="optical_frame")),
        camera_model=camera_model,
    )
    cas.camera_observation = CameraObservation(
        camera=camera,
        effective_camera_model=camera_model,
        world_T_camera=HomogeneousTransformationMatrix3Dimensional(
            reference_frame=Body(name=PrefixedName(name="world")), child_frame=camera.root
        ),
        timestamp_nanoseconds=0,
    )
    return annotator


def masked_hypothesis(*, x: int, y: int, width: int, height: int) -> ObjectHypothesis:
    """
    :return: A hypothesis whose mask covers its whole region of the color image.
    """
    hypothesis = ObjectHypothesis()
    hypothesis.roi.roi.pos.x = x
    hypothesis.roi.roi.pos.y = y
    hypothesis.roi.roi.width = width
    hypothesis.roi.roi.height = height
    hypothesis.roi.mask = numpy.full((height, width), 255, dtype=numpy.uint8)
    return hypothesis


# %% points from masks


def test_the_mask_selects_the_corresponding_points(
    annotator_on_half_resolution_depth: MaskPointCloudAnnotator,
) -> None:
    """
    A color mask selects the corresponding points at half resolution.
    """
    annotator = annotator_on_half_resolution_depth
    hypothesis = masked_hypothesis(x=2, y=0, width=4, height=2)
    annotator.get_cas().annotations.append(hypothesis)

    annotator.update()

    numpy.testing.assert_allclose(
        numpy.asarray(hypothesis.points.points),
        [[-0.25, -0.5, 1.0], [0.0, -0.5, 1.0]],
    )


def test_a_masked_hypothesis_gets_the_depth_measurements_inside_its_mask(
    annotator_on_half_resolution_depth: MaskPointCloudAnnotator,
) -> None:
    """
    The 4 by 4 color pixels of the mask cover 2 by 2 depth pixels, each one meter away.
    """
    annotator = annotator_on_half_resolution_depth
    hypothesis = masked_hypothesis(x=2, y=2, width=4, height=4)
    annotator.get_cas().annotations.append(hypothesis)

    assert annotator.update() == Status.SUCCESS

    points = numpy.asarray(hypothesis.points.points)
    assert len(points) == 4
    numpy.testing.assert_allclose(points[:, 2], 1.0)


def test_a_hypothesis_with_points_keeps_them(
    annotator_on_half_resolution_depth: MaskPointCloudAnnotator,
) -> None:
    """
    Points another annotator already gave a hypothesis are not replaced.
    """
    annotator = annotator_on_half_resolution_depth
    hypothesis = masked_hypothesis(x=2, y=2, width=4, height=4)
    points = open3d.geometry.PointCloud()
    hypothesis.points = points
    annotator.get_cas().annotations.append(hypothesis)

    annotator.update()

    assert hypothesis.points is points


def test_a_hypothesis_without_a_mask_gets_no_points(
    annotator_on_half_resolution_depth: MaskPointCloudAnnotator,
) -> None:
    """
    A hypothesis found without segmentation has no mask to take points from.
    """
    annotator = annotator_on_half_resolution_depth
    hypothesis = ObjectHypothesis()
    annotator.get_cas().annotations.append(hypothesis)

    annotator.update()

    assert hypothesis.points is None
