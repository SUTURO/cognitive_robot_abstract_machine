"""
Tests for the doing-laundry analysis engine reading every frame for all its subtrees and
routing each of its queries to the subtree that answers it.
"""

from __future__ import annotations

# %% Imports
import copy
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
import open3d
import pytest
from py_trees.blackboard import Blackboard
from py_trees.common import Status
from py_trees.composites import Composite
from rclpy.node import Node
from robokudo.annotators.cluster_pose_bounding_box import (
    ClusterPoseBoundingBoxAnnotator,
)
from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.core import ThreadedAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.laundry.laundry_grasp_pose import LaundryGraspPoseAnnotator
from robokudo.annotators.laundry.laundry_grasp_result import LaundryGraspResultAnnotator
from robokudo.annotators.laundry.tshirt_keypoints import TShirtKeypointAnnotator
from robokudo.annotators.mask_point_cloud import MaskPointCloudAnnotator
from robokudo.annotators.open_vocabulary_object_detection_annotator import (
    OpenVocabularyObjectDetectionAnnotator,
    Owlv2ForObjectDetection,
    Owlv2Processor,
)
from robokudo.annotators.outputs import AnnotatorOutputs
from robokudo.annotators.query import GenerateQueryResult
from robokudo.cas import CAS
from robokudo.descriptors.analysis_engines.doing_laundry import (
    AnalysisEngine,
    DoingLaundryQuery,
)
from robokudo.pipeline import Pipeline
from robokudo.tree_components.query_based_task_scheduler import QueryBasedScheduler
from robokudo.types.annotation import PoseAnnotation
from robokudo.types.laundry import LaundryBasketClassName
from robokudo.types.scene import ObjectHypothesis
from robokudo.types.tshirt_keypoints import GarmentKeypoint
from robokudo.utils.file_loader import FileLoader
from robokudo_msgs.action import Query
from transformers import VitPoseForPoseEstimation

from ..dataset.laundry_basket_on_floor import LaundryBasketScene

# %% Fixtures


@pytest.fixture
def pipeline(node: Node, monkeypatch: pytest.MonkeyPatch) -> Pipeline:
    """
    :return: The pipeline of the engine, built without loading the detection,
        segmentation and keypoint models.
    """
    monkeypatch.setattr(Owlv2Processor, "from_pretrained", MagicMock())
    monkeypatch.setattr(Owlv2ForObjectDetection, "from_pretrained", MagicMock())
    monkeypatch.setattr(
        "robokudo.annotators.open_vocabulary_object_detection_annotator.SegmentAnythingModel",
        MagicMock(),
    )
    keypoint_model = MagicMock()
    keypoint_model.return_value.to.return_value.eval.return_value.config.num_labels = (
        len(GarmentKeypoint)
    )
    monkeypatch.setattr(VitPoseForPoseEstimation, "from_pretrained", keypoint_model)
    monkeypatch.setattr(
        FileLoader,
        "get_path_to_file_in_ros_package",
        MagicMock(return_value=Path("garment_keypoints_2fold")),
    )
    return AnalysisEngine().implementation()


@pytest.fixture
def scheduler(pipeline: Pipeline) -> QueryBasedScheduler:
    """
    :return: The query scheduler of the engine.
    """
    (scheduler,) = [
        behaviour
        for behaviour in pipeline.iterate()
        if isinstance(behaviour, QueryBasedScheduler)
    ]
    return scheduler


# %% Reading the camera


def test_the_pipeline_reads_and_preprocesses_every_frame_for_all_subtrees(
    pipeline: Pipeline, scheduler: QueryBasedScheduler
) -> None:
    """
    Each pipeline iteration reads one frame, so that its outputs are shown once the
    subtree of the query is done with it.
    """
    pipeline_child_types = {type(child) for child in pipeline.children}
    subtree_types = {
        type(behaviour)
        for subtree in scheduler.tasks.values()
        for behaviour in subtree.iterate()
    }

    assert {CollectionReaderAnnotator, ImagePreprocessorAnnotator} <= (
        pipeline_child_types
    )
    assert not {CollectionReaderAnnotator, ImagePreprocessorAnnotator} & subtree_types


# %% Routing


def test_a_tshirt_pile_query_answers_once_with_the_grasp(
    scheduler: QueryBasedScheduler,
) -> None:
    """
    The T-shirt pile subtree finds the grasp in a single frame and answers the query
    with it.
    """
    route = scheduler.filter_function(Query.Goal(query=DoingLaundryQuery.TSHIRT_PILE))

    subtree_types = {type(behaviour) for behaviour in scheduler.tasks[route].iterate()}

    assert {LaundryGraspPoseAnnotator, LaundryGraspResultAnnotator} <= subtree_types


def test_the_tshirt_pile_grasp_reads_the_hand_width_off_the_robot_in_use(
    scheduler: QueryBasedScheduler,
) -> None:
    """
    The engine sets no hand width, so the grasp keeps the open fingers of whichever
    robot shares its world clear of the basket's walls.
    """
    route = scheduler.filter_function(Query.Goal(query=DoingLaundryQuery.TSHIRT_PILE))

    (grasp_annotator,) = [
        behaviour
        for behaviour in scheduler.tasks[route].iterate()
        if isinstance(behaviour, LaundryGraspPoseAnnotator)
    ]
    assert grasp_annotator.descriptor.parameters.gripper_maximum_opening is None


def test_a_find_basket_query_answers_once_with_the_pose_of_the_basket(
    scheduler: QueryBasedScheduler,
) -> None:
    """
    The find-basket subtree detects only laundry baskets, estimates their pose and
    answers the query with it.
    """
    route = scheduler.filter_function(Query.Goal(query=DoingLaundryQuery.FIND_BASKET))

    subtree_behaviours = list(scheduler.tasks[route].iterate())
    (detection,) = [
        behaviour
        for behaviour in subtree_behaviours
        if isinstance(behaviour, OpenVocabularyObjectDetectionAnnotator)
    ]
    subtree_types = {type(behaviour) for behaviour in subtree_behaviours}
    assert detection.descriptor.parameters.classes == list(LaundryBasketClassName)
    assert {ClusterPoseBoundingBoxAnnotator, GenerateQueryResult} <= subtree_types


def basket_pose_from_find_basket_subtree(
    *,
    scheduler: QueryBasedScheduler,
    cas: CAS,
    smear_depth_behind_the_rim: bool = False,
) -> PoseAnnotation:
    """
    Preprocess the frame in a CAS holding the detected basket as the engine does, then
    run the find-basket subtree on it, but for its detector and its answer.

    :param smear_depth_behind_the_rim: Whether to add points behind the basket's rim to
        its point cloud once it was built, as a depth camera measures them where the rim
        meets the floor far behind it.
    :return: The pose the subtree estimates for the basket, every step having succeeded.
    """
    route = scheduler.filter_function(Query.Goal(query=DoingLaundryQuery.FIND_BASKET))
    subtree = scheduler.tasks[route]
    preprocessor = ImagePreprocessorAnnotator(name="ImagePreprocessor")
    pipeline = Pipeline()
    pipeline.add_children([preprocessor, subtree])
    pipeline.cas = cas
    Blackboard().get("annotator_output_pipeline_map_buffer").map[pipeline.name] = (
        AnnotatorOutputs()
    )
    (basket,) = cas.filter_annotations_by_type(type_to_include=ObjectHypothesis)
    leaves = [
        behaviour
        for behaviour in subtree.iterate()
        if not isinstance(behaviour, Composite)
    ]
    for behaviour in [preprocessor, *leaves]:
        if isinstance(
            behaviour, (OpenVocabularyObjectDetectionAnnotator, GenerateQueryResult)
        ):
            continue
        status = (
            behaviour.compute()
            if isinstance(behaviour, ThreadedAnnotator)
            else behaviour.update()
        )
        assert status == Status.SUCCESS
        if smear_depth_behind_the_rim and isinstance(
            behaviour, MaskPointCloudAnnotator
        ):
            points = np.asarray(basket.points.points)
            rim = points[np.argsort(points[:, 2])[:50]]
            behind_the_rim = rim + np.outer(np.linspace(0.1, 0.5, len(rim)), [0, 0, 1])
            basket.points.points.extend(open3d.utility.Vector3dVector(behind_the_rim))
    pipeline.remove_child(subtree)
    (pose,) = CAS.filter_by_type(
        type_to_include=PoseAnnotation, input_list=basket.annotations
    )
    return pose


@pytest.mark.usefixtures("annotator_output_buffer")
def test_a_find_basket_query_estimates_the_pose_from_the_depth_points_of_the_basket(
    scheduler: QueryBasedScheduler, cas: CAS, basket: ObjectHypothesis
) -> None:
    """
    The detector only segments the basket, so the subtree estimates its pose from the
    depth points its mask covers, centred on them.
    """
    pose = basket_pose_from_find_basket_subtree(scheduler=scheduler, cas=cas)

    assert np.allclose(
        pose.translation,
        basket.points.get_axis_aligned_bounding_box().get_center(),
    )


@pytest.mark.usefixtures("annotator_output_buffer")
def test_a_find_basket_pose_ignores_the_floor_a_segmentation_spills_onto(
    scheduler: QueryBasedScheduler,
    scene: LaundryBasketScene,
    cas: CAS,
    basket: ObjectHypothesis,
) -> None:
    """
    Depth points of the floor beside the basket that its mask covers leave the pose
    where the basket's own points put it.
    """
    expected = basket_pose_from_find_basket_subtree(
        scheduler=scheduler, cas=copy.deepcopy(cas)
    )
    basket.roi.roi = scene.spilled_basket_region()
    basket.roi.mask = scene.spilled_basket_mask()

    pose = basket_pose_from_find_basket_subtree(scheduler=scheduler, cas=cas)

    assert np.allclose(pose.translation, expected.translation)


@pytest.mark.usefixtures("annotator_output_buffer", "basket")
def test_depth_smeared_behind_the_rim_does_not_move_the_basket(
    scheduler: QueryBasedScheduler, cas: CAS
) -> None:
    """
    The points a depth camera measures between the basket's rim and the floor far behind
    it do not stretch the basket away from the camera.
    """
    expected = basket_pose_from_find_basket_subtree(
        scheduler=scheduler, cas=copy.deepcopy(cas)
    )

    pose = basket_pose_from_find_basket_subtree(
        scheduler=scheduler, cas=cas, smear_depth_behind_the_rim=True
    )

    assert pose.translation == pytest.approx(expected.translation, abs=0.01)


def test_a_folding_keypoints_query_finds_the_keypoints_with_the_suturo_model(
    scheduler: QueryBasedScheduler,
) -> None:
    """
    The folding-keypoints query is answered by the T-shirt keypoint subtree, with the
    keypoint model kept in the ``robokudo_suturo`` package.
    """
    route = scheduler.filter_function(
        Query.Goal(query=DoingLaundryQuery.FOLDING_KEYPOINTS)
    )

    subtree_types = {type(behaviour) for behaviour in scheduler.tasks[route].iterate()}

    assert TShirtKeypointAnnotator in subtree_types
    FileLoader.get_path_to_file_in_ros_package.assert_called_with(
        ros_package_name="robokudo_suturo",
        relative_path="weights/garment_keypoints_2fold",
    )


def test_every_query_of_the_challenge_has_a_subtree(
    scheduler: QueryBasedScheduler,
) -> None:
    """
    Each query name routes to a subtree of its own.
    """
    routes = {
        scheduler.filter_function(Query.Goal(query=query_name))
        for query_name in DoingLaundryQuery
    }

    assert routes == set(scheduler.tasks)


def test_an_unknown_query_has_no_subtree(scheduler: QueryBasedScheduler) -> None:
    """
    A query the challenge does not know is left without a subtree, which aborts it.
    """
    route = scheduler.filter_function(Query.Goal(query="dance"))

    assert route not in scheduler.tasks
