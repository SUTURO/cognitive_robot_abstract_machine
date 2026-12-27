"""
Subtree that finds the T-shirts lying on the surface in front of the robot, locates
their keypoints on that surface and answers its query with them.
"""

from __future__ import annotations

# %% Imports
from dataclasses import dataclass
from pathlib import Path

from py_trees.composites import Sequence

from robokudo.analysis_engine import SubtreeInterface
from robokudo.annotators.cluster_pose_bounding_box import (
    ClusterPoseBoundingBoxAnnotator,
)
from robokudo.annotators.laundry.cloth_edges import ClothEdgeAnnotator
from robokudo.annotators.laundry.tshirt_keypoint_estimator import (
    TShirtKeypointEstimator,
)
from robokudo.annotators.laundry.tshirt_keypoints import TShirtKeypointAnnotator
from robokudo.annotators.mask_point_cloud import MaskPointCloudAnnotator
from robokudo.annotators.open_vocabulary_object_detection_annotator import (
    OpenVocabularyObjectDetectionAnnotator,
)
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.annotators.query import GenerateQueryResult
from robokudo.types.tshirt_keypoints import TShirtClassName

# %% subtree


@dataclass(kw_only=True)
class Subtree(SubtreeInterface):
    """
    In a single frame, detects the surface plane and the T-shirts on it, places each
    shirt's keypoints and edges on the surface, and answers the query with the shirts,
    each keypoint a pose named after it together with the detector's confidence in it,
    and each visible edge the pose of a gripper approaching it.
    """

    keypoint_model_directory: Path
    """
    The directory the garment keypoint model was saved to.
    """

    def name(self) -> str:
        """
        :return: ``tshirt_keypoints``, the name of the subtree.
        """
        return "tshirt_keypoints"

    def implementation(self) -> Sequence:
        """
        :return: The sequence that detects the surface and the T-shirts, locates their
            keypoints and answers the query.
        """
        detection_descriptor = OpenVocabularyObjectDetectionAnnotator.descriptor_type()
        detection_descriptor.parameters.classes = list(TShirtClassName)
        detection_descriptor.parameters.precision_mode = True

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
                ClothEdgeAnnotator(),
                MaskPointCloudAnnotator(name="TShirtMaskPointCloud"),
                ClusterPoseBoundingBoxAnnotator(name="TShirtClusterPoseBB"),
                GenerateQueryResult(name="TShirtKeypointsQueryResult"),
            ]
        )
        return sequence
