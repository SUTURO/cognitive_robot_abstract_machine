"""
RoboKudo pipeline that, for each query, detects the objects in the head camera image
with YOLO, segments them with Segment Anything, has the HSR say them out loud one by one
with where they lie and answers with them, each with its pose: first the 6D pose
FoundationPose estimates for the textured objects of the ROS package ``iai_objects``,
then for every object the pose of the box around its points.

.. note::
    Needs the ROS package ``iai_objects`` and everything
    :mod:`robokudo.annotators.foundation_pose_estimator` needs.
"""

from __future__ import annotations

from dataclasses import dataclass

from robokudo.analysis_engine import AnalysisEngineInterface
from robokudo.annotators.cluster_pose_bb import ClusterPoseBBAnnotator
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

from perception_m1_robokudo.annotators.located_objects_announcer import (
    LocatedObjectsAnnouncer,
)
from perception_m1_robokudo.descriptors.analysis_engines.say_what_is_seen import (
    ModelFile,
)
from perception_m1_robokudo.textured_objects import TexturedObject

# %% the analysis engine


@dataclass(kw_only=True)
class AnalysisEngine(AnalysisEngineInterface):
    """
    For each query, detects the objects in one head camera image, says them and answers
    with them, each with its poses in the camera frame: the textured objects of
    :class:`TexturedObject` first with the pose FoundationPose estimates.
    """

    pretrained_model: str = str(ModelFile.ULTIMATE_MODEL_V8)
    """
    Absolute path of the YOLO weights, so RoboKudo's own models directory is not read.
    """

    detection_threshold: float = 0.6
    """
    Minimum confidence of a detection to be posed and answered.
    """

    announces_objects: bool = True
    """
    Whether the HSR says the detected objects out loud for each query.
    """

    def name(self) -> str:
        return "pose_what_is_seen"

    def implementation(self) -> Pipeline:
        detection_descriptor = YoloAnnotator.Descriptor()
        detection_descriptor.parameters.pretrained_model = self.pretrained_model
        detection_descriptor.parameters.threshold = self.detection_threshold
        detection_descriptor.parameters.precision_mode = True

        pose_descriptor = FoundationPoseAnnotator.Descriptor()
        pose_descriptor.parameters.class_meshes = [
            textured_object.class_mesh for textured_object in TexturedObject
        ]
        pose_descriptor.parameters.visualize_object_mesh = True
        pose_descriptor.parameters.pose_update_mode = EstimateAllObjects()

        pipeline = Pipeline("PoseWhatIsSeen")
        pipeline.add_children(
            [
                pipeline_init(),
                QueryAnnotator(),
                CollectionReaderAnnotator(
                    descriptor=CollectionReaderDescriptorFactory.create_descriptor(
                        "hsr_ros2"
                    )
                ),
                ImagePreprocessorAnnotator(),
                YoloAnnotator(descriptor=detection_descriptor),
                FoundationPoseAnnotator(
                    pose_estimator=FoundationPoseEstimator(),
                    descriptor=pose_descriptor,
                ),
                ClusterPoseBBAnnotator(),
                *([LocatedObjectsAnnouncer()] if self.announces_objects else []),
                GenerateQueryResult(),
                ActionServerCheck(),
            ]
        )
        return pipeline
