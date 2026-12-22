"""
RoboKudo pipeline that answers each query with the objects YOLO detects in the head
camera image, each with its pose: the 6D pose FoundationPose estimates for the textured
objects of ``iai_objects``, and for every object the pose of the box around its points.

.. note::
    Needs everything :mod:`robokudo.annotators.foundation_pose_estimator` needs.
"""

from __future__ import annotations

from dataclasses import dataclass

from robokudo.analysis_engine import AnalysisEngineInterface
from robokudo.annotators.cluster_pose_bounding_box import (
    ClusterPoseBoundingBoxAnnotator,
)
from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.foundation_pose import (
    EstimateAllObjects,
    FoundationPoseAnnotator,
)
from robokudo.annotators.foundation_pose_estimator import FoundationPoseEstimator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.query import GenerateQueryResult, QueryAnnotator
from robokudo.annotators.yolo_annotator import YoloAnnotator
from robokudo.behaviours.action_server_checks import ActionServerCheck
from robokudo.descriptors.factories.cr_descriptor_factory import (
    CollectionReaderDescriptorFactory,
)
from robokudo.idioms import pipeline_init
from robokudo.pipeline import Pipeline

from perception.robokudo_pipeline.textured_objects import TexturedObject
from perception.robokudo_pipeline.yolo_weights import ModelFile

# %% the analysis engine


@dataclass(kw_only=True)
class AnalysisEngine(AnalysisEngineInterface):
    """
    For each query, detects the objects in one head camera image and answers with them,
    each with its poses in the camera frame: the textured objects of
    :class:`TexturedObject` first with the pose FoundationPose estimates.
    """

    pretrained_model: str = str(ModelFile.ULTIMATE_MODEL_V11)
    """
    Absolute path of the YOLO weights, so RoboKudo's own models directory is not read.
    """

    detection_threshold: float = 0.6
    """
    Minimum confidence of a detection to be posed and answered.
    """

    def name(self) -> str:
        return "shelf_objects"

    def implementation(self) -> Pipeline:
        detection_descriptor = YoloAnnotator.descriptor_type()
        detection_descriptor.parameters.pretrained_model = self.pretrained_model
        detection_descriptor.parameters.threshold = self.detection_threshold
        detection_descriptor.parameters.precision_mode = True

        pose_descriptor = FoundationPoseAnnotator.descriptor_type()
        pose_descriptor.parameters.class_meshes = [
            textured_object.class_mesh for textured_object in TexturedObject
        ]
        pose_descriptor.parameters.visualize_object_mesh = True
        pose_descriptor.parameters.pose_update_mode = EstimateAllObjects()

        pipeline = Pipeline("ShelfObjects")
        pipeline.add_children(
            [
                pipeline_init(),
                QueryAnnotator(),
                CollectionReaderAnnotator(
                    descriptor=CollectionReaderDescriptorFactory.create_descriptor(
                        camera="hsr_ros2"
                    )
                ),
                ImagePreprocessorAnnotator(),
                YoloAnnotator(descriptor=detection_descriptor),
                FoundationPoseAnnotator(
                    pose_estimator=FoundationPoseEstimator(),
                    descriptor=pose_descriptor,
                ),
                ClusterPoseBoundingBoxAnnotator(),
                GenerateQueryResult(),
                ActionServerCheck(),
            ]
        )
        return pipeline
