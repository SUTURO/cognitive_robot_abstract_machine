"""
Tests for offering the steady grasp on the laundry in a basket as the active query's
result.
"""

from __future__ import annotations

# %% Imports
import numpy as np
import pytest
from krrood_spatial_math.spatial_types import Pose
from py_trees.blackboard import Blackboard
from py_trees.common import Status
from semantic_digital_twin.adapters.ros.msg_converter import SemDTToRos2Converter
from semantic_digital_twin.world import World

from robokudo.annotators.laundry.laundry_grasp_result import LaundryGraspResultAnnotator
from robokudo.cas import CAS
from robokudo.identifier import BBIdentifier
from robokudo.types.annotation import Classification
from robokudo.types.cv import Point2D
from robokudo.types.laundry import (
    LaundryBasketClassName,
    LaundryGraspAnnotation,
    SteadyLaundryGraspAnnotation,
)
from robokudo.types.scene import ObjectHypothesis

from ..dataset.annotator_pipeline import update_in_pipeline

pytestmark = pytest.mark.usefixtures("annotator_output_buffer")

# %% Fixtures


@pytest.fixture
def result_annotator() -> LaundryGraspResultAnnotator:
    """
    :return: The annotator, with no interim result offered yet.
    """
    Blackboard().set(BBIdentifier.QUERY_INTERIM_RESULT, None)
    return LaundryGraspResultAnnotator()


def laundry_grasp(*, world: World, x: float, height: float) -> LaundryGraspAnnotation:
    """
    :return: A top-down grasp at the given x and height in the world frame.
    """
    return LaundryGraspAnnotation(
        pixel=Point2D(x=10, y=20),
        height_above_floor=height,
        grasp_pose=Pose.from_xyz_rpy(
            x=x, y=0.5, z=height, pitch=np.pi / 2, yaw=0.3, reference_frame=world.root
        ),
    )


@pytest.fixture
def steady_grasp(perception_world: World) -> LaundryGraspAnnotation:
    """
    :return: The grasp held steady across the stream's frames.
    """
    return laundry_grasp(world=perception_world, x=-1.0, height=0.3)


@pytest.fixture
def cas_with_steady_grasp(
    perception_world: World, steady_grasp: LaundryGraspAnnotation
) -> CAS:
    """
    :return: A CAS with the steady grasp and a basket whose grasp in this frame lies
        elsewhere and higher.
    """
    cas = CAS()
    basket = ObjectHypothesis()
    basket.annotations.append(
        Classification(classname=LaundryBasketClassName.LAUNDRY_BASKET, confidence=0.9)
    )
    basket.annotations.append(laundry_grasp(world=perception_world, x=1.0, height=0.5))
    cas.annotations.append(basket)
    cas.annotations.append(SteadyLaundryGraspAnnotation(grasp=steady_grasp))
    return cas


# %% Offering the result


def test_the_steady_grasp_is_offered_as_the_active_query_result(
    result_annotator: LaundryGraspResultAnnotator,
    cas_with_steady_grasp: CAS,
    steady_grasp: LaundryGraspAnnotation,
) -> None:
    """
    The result holds the steady grasp, not this frame's grasp.
    """
    status = update_in_pipeline(result_annotator, cas_with_steady_grasp)

    (designator,) = Blackboard().get(BBIdentifier.QUERY_INTERIM_RESULT).res
    assert status == Status.SUCCESS
    assert designator.pose == [SemDTToRos2Converter.convert(steady_grasp.grasp_pose)]


def test_a_frame_without_a_steady_grasp_offers_no_result(
    result_annotator: LaundryGraspResultAnnotator, cas_with_steady_grasp: CAS
) -> None:
    """
    Until a grasp is held steady, the frame offers no result.
    """
    cas_with_steady_grasp.annotations = [
        annotation
        for annotation in cas_with_steady_grasp.annotations
        if not isinstance(annotation, SteadyLaundryGraspAnnotation)
    ]
    status = update_in_pipeline(result_annotator, cas_with_steady_grasp)

    assert status == Status.SUCCESS
    assert Blackboard().get(BBIdentifier.QUERY_INTERIM_RESULT) is None
