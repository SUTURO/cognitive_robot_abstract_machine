"""
Subtree that finds the T-shirts lying on the surface in front of the robot, locates
their keypoints on that surface, answers its query with them and records them in the
semantic digital twin.
"""

from __future__ import annotations

# %% Imports
from dataclasses import dataclass
from pathlib import Path

from py_trees.composites import Sequence

from robokudo.analysis_engine import SubtreeInterface
from robokudo.annotators.cluster_pose_bb import ClusterPoseBBAnnotator
from robokudo.annotators.mask_point_cloud import MaskPointCloudAnnotator
from robokudo.annotators.open_vocabulary_object_detection_annotator import (
    OpenVocabularyObjectDetectionAnnotator,
)
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.annotators.query import GenerateQueryResult
from robokudo.annotators.semantic_annotation_connector import (
    SemanticAnnotationConnector,
)
from robokudo.annotators.semantic_world_connector import SemanticDigitalTwinConnector
from robokudo.annotators.laundry.tshirt_keypoint_connector import (
    TShirtKeypointConnector,
)
from robokudo.annotators.laundry.tshirt_keypoint_estimator import (
    TShirtKeypointEstimator,
)
from robokudo.annotators.laundry.tshirt_keypoints import TShirtKeypointAnnotator
from robokudo.types.tshirt_keypoints import TShirtClassName
from semantic_digital_twin.semantic_annotations.semantic_annotations import TShirt

# %% subtree


@dataclass(kw_only=True)
class Subtree(SubtreeInterface):
    """
    In a single frame, detects the surface plane and the T-shirts on it, places each
    shirt's keypoints on the surface, records each shirt as a :class:`TShirt` whose
    landmarks are its keypoints, and answers the query with the shirts, each keypoint a
    pose named after it together with the detector's confidence in it.
    """

    keypoint_model_directory: Path
    """
    The directory the T-shirt keypoint model was saved to.
    """

    def name(self) -> str:
        """
        :return: ``tshirt_keypoints``, the name of the subtree.
        """
        return "tshirt_keypoints"

    def implementation(self) -> Sequence:
        """
        :return: The sequence that detects the surface and the T-shirts, locates their
            keypoints, records them in the semantic digital twin and answers the query.
        """
        detection_descriptor = OpenVocabularyObjectDetectionAnnotator.Descriptor()
        detection_descriptor.parameters.classes = list(TShirtClassName)
        detection_descriptor.parameters.precision_mode = True

        annotation_descriptor = SemanticAnnotationConnector.Descriptor()
        annotation_descriptor.parameters.semantic_annotation_types = {
            classname: TShirt for classname in TShirtClassName
        }

        sequence = Sequence("T-shirt Keypoints", memory=True)
        sequence.add_children(
            [
                PlaneAnnotator(name="TShirtSurfacePlaneDetection"),
                OpenVocabularyObjectDetectionAnnotator(
                    name="TShirtDetection", descriptor=detection_descriptor
                ),
                TShirtKeypointAnnotator(
                    estimator=TShirtKeypointEstimator.from_directory(
                        directory=self.keypoint_model_directory
                    )
                ),
                MaskPointCloudAnnotator(name="TShirtMaskPointCloud"),
                ClusterPoseBBAnnotator(name="TShirtClusterPoseBB"),
                SemanticDigitalTwinConnector(name="TShirtSemanticWorldConnector"),
                SemanticAnnotationConnector(
                    name="TShirtSemanticAnnotationConnector",
                    descriptor=annotation_descriptor,
                ),
                TShirtKeypointConnector(),
                GenerateQueryResult(name="TShirtKeypointsQueryResult"),
            ]
        )
        return sequence
