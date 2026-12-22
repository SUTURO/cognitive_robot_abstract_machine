"""
Subtree that finds the pile of T-shirts in a laundry basket and answers its query with
where to grasp the pile from above.
"""

from __future__ import annotations

# %% Imports
from dataclasses import dataclass

from py_trees.composites import Sequence

from robokudo.analysis_engine import SubtreeInterface
from robokudo.annotators.laundry.laundry_grasp_pose import LaundryGraspPoseAnnotator
from robokudo.annotators.laundry.laundry_grasp_result import LaundryGraspResultAnnotator
from robokudo.annotators.open_vocabulary_object_detection_annotator import (
    OpenVocabularyObjectDetectionAnnotator,
)
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.descriptors.analysis_engines.subtree_laundry_poses import (
    Subtree as LaundryPosesSubtree,
)
from robokudo.types.laundry import LaundryBasketClassName, LaundryClassName

# %% subtree


@dataclass(kw_only=True)
class Subtree(SubtreeInterface):
    """
    In a single frame, finds a top-down grasp on the highest laundry in a detected
    basket that keeps the fingers clear of its walls, and answers the query with the
    grasp.
    """

    def name(self) -> str:
        """
        :return: ``tshirt_pile``, the name of the subtree.
        """
        return "tshirt_pile"

    def implementation(self) -> Sequence:
        """
        :return: The sequence that detects the baskets and their laundry, finds the
            grasp and answers the query with it.
        """
        detection_descriptor = OpenVocabularyObjectDetectionAnnotator.descriptor_type()
        detection_descriptor.parameters.classes = [
            *LaundryBasketClassName,
            *LaundryClassName,
        ]
        detection_descriptor.parameters.precision_mode = True

        sequence = Sequence("T-shirt Pile", memory=True)
        sequence.add_children(
            [
                OpenVocabularyObjectDetectionAnnotator(
                    name="LaundryBasketDetection", descriptor=detection_descriptor
                ),
                PlaneAnnotator(name="FloorPlaneDetection"),
                LaundryGraspPoseAnnotator(),
                LaundryPosesSubtree(
                    behaviour_name_prefix="TShirtPile"
                ).implementation(),
                LaundryGraspResultAnnotator(),
            ]
        )
        return sequence
