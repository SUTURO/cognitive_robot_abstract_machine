"""
Subtree that finds the pile of T-shirts in a laundry basket, records the basket, the
pile and where to grasp the pile from above in the semantic digital twin, and answers
its query with the grasp.
"""

from __future__ import annotations

# %% Imports
from dataclasses import dataclass

from py_trees.composites import Sequence

from robokudo.analysis_engine import SubtreeInterface
from robokudo.annotators.laundry.laundry_grasp_connector import LaundryGraspConnector
from robokudo.annotators.laundry.laundry_grasp_pose import LaundryGraspPoseAnnotator
from robokudo.annotators.laundry.laundry_grasp_result import LaundryGraspResultAnnotator
from robokudo.annotators.open_vocabulary_object_detection_annotator import (
    OpenVocabularyObjectDetectionAnnotator,
)
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.descriptors.analysis_engines.subtree_laundry_world import (
    Subtree as LaundryWorldSubtree,
)
from robokudo.types.laundry import LaundryBasketClassName, LaundryClassName

# %% subtree


@dataclass(kw_only=True)
class Subtree(SubtreeInterface):
    """
    In a single frame, finds a top-down grasp on the highest laundry in a detected
    basket that keeps the fingers clear of its walls, records the basket as a
    :class:`LaundryBasket` holding the grasp and its laundry as :class:`Cloth` in the
    semantic digital twin, and answers the query with the grasp.
    """

    gripper_maximum_opening: float
    """
    The widest the gripper of the robot in use opens, in metres.
    """

    def name(self) -> str:
        """
        :return: ``tshirt_pile``, the name of the subtree.
        """
        return "tshirt_pile"

    def implementation(self) -> Sequence:
        """
        :return: The sequence that detects the baskets and their laundry, finds the
            grasp, records the baskets, their laundry and the grasp in the semantic
            digital twin and answers the query with the grasp.
        """
        detection_descriptor = OpenVocabularyObjectDetectionAnnotator.Descriptor()
        detection_descriptor.parameters.classes = [
            *LaundryBasketClassName,
            *LaundryClassName,
        ]
        detection_descriptor.parameters.precision_mode = True

        grasp_descriptor = LaundryGraspPoseAnnotator.Descriptor()
        grasp_descriptor.parameters.gripper_maximum_opening = (
            self.gripper_maximum_opening
        )

        sequence = Sequence("T-shirt Pile", memory=True)
        sequence.add_children(
            [
                OpenVocabularyObjectDetectionAnnotator(
                    name="LaundryBasketDetection", descriptor=detection_descriptor
                ),
                PlaneAnnotator(name="FloorPlaneDetection"),
                LaundryGraspPoseAnnotator(descriptor=grasp_descriptor),
                LaundryWorldSubtree(
                    behaviour_name_prefix="TShirtPile"
                ).implementation(),
                LaundryGraspConnector(),
                LaundryGraspResultAnnotator(),
            ]
        )
        return sequence
