"""
Tests for answering the query with the grasp on the laundry in each basket.
"""

from __future__ import annotations

# %% Imports
import numpy as np
import pytest
from krrood_spatial_math.spatial_types import Pose3Dimensional
from py_trees.blackboard import Blackboard
from py_trees.common import Status
from robokudo.annotators.laundry.laundry_grasp_result import LaundryGraspResultAnnotator
from robokudo.cas import CAS
from robokudo.identifier import BBIdentifier
from robokudo.types.annotation import Classification
from robokudo.types.cv import Point2D
from robokudo.types.laundry import LaundryBasketClassName, LaundryGraspAnnotation
from robokudo.types.scene import ObjectHypothesis
from semantic_digital_twin.adapters.ros.msg_converter import SemDTToRos2Converter
from semantic_digital_twin.world import World

from ..dataset.annotator_pipeline import update_in_pipeline

pytestmark = pytest.mark.usefixtures("annotator_output_buffer")

# %% Fixtures


@pytest.fixture
def result_annotator() -> LaundryGraspResultAnnotator:
    """
    :return: The annotator, with no answer sent yet.
    """
    Blackboard().set(BBIdentifier.QUERY_ANSWER, None)
    return LaundryGraspResultAnnotator()


def laundry_grasp(*, world: World, x: float, height: float) -> LaundryGraspAnnotation:
    """
    :return: A top-down grasp at the given x and height in the world frame.
    """
    return LaundryGraspAnnotation(
        pixel=Point2D(x=10, y=20),
        height_above_floor=height,
        grasp_pose=Pose3Dimensional.from_xyz_rpy(
            x=x, y=0.5, z=height, pitch=np.pi / 2, yaw=0.3, reference_frame=world.root
        ),
    )


def basket_with(*, grasps: list[LaundryGraspAnnotation]) -> ObjectHypothesis:
    """
    :param grasps: The grasps found on the basket's laundry, oldest first.
    :return: A detected laundry basket annotated with the grasps.
    """
    basket = ObjectHypothesis()
    basket.annotations.append(
        Classification(classname=LaundryBasketClassName.LAUNDRY_BASKET, confidence=0.9)
    )
    basket.annotations.extend(grasps)
    return basket


# %% Answering the query


def test_the_query_is_answered_with_the_latest_grasp_of_each_basket(
    result_annotator: LaundryGraspResultAnnotator, perception_world: World
) -> None:
    """
    Each basket with a grasp gives one designator, posed at its latest grasp, which is
    the grasp recorded as the laundry's pinch.
    """
    latest = laundry_grasp(world=perception_world, x=-1.0, height=0.3)
    cas = CAS()
    cas.annotations.append(
        basket_with(
            grasps=[laundry_grasp(world=perception_world, x=1.0, height=0.5), latest]
        )
    )
    cas.annotations.append(basket_with(grasps=[]))

    status = update_in_pipeline(result_annotator, cas)

    (designator,) = Blackboard().get(BBIdentifier.QUERY_ANSWER).res
    assert status == Status.SUCCESS
    assert designator.pose == [SemDTToRos2Converter.convert(data=latest.grasp_pose)]


def test_a_frame_without_a_grasp_answers_the_query_with_no_designators(
    result_annotator: LaundryGraspResultAnnotator,
) -> None:
    """
    Without a grasp the query is still answered, so that its client learns none was
    found.
    """
    cas = CAS()
    cas.annotations.append(basket_with(grasps=[]))

    status = update_in_pipeline(result_annotator, cas)

    assert status == Status.SUCCESS
    assert list(Blackboard().get(BBIdentifier.QUERY_ANSWER).res) == []
