"""
Subtree that tracks the pile of T-shirts in a laundry basket, records the basket, the
pile and where to grasp the pile from above in the semantic digital twin, and offers the
grasp as the query's result.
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
from robokudo.annotators.laundry.steady_laundry_grasp import SteadyLaundryGraspAnnotator
from robokudo.behaviours.query_stream import QueryStream, StartQueryStream
from robokudo.descriptors.analysis_engines.subtree_laundry_world import (
    Subtree as LaundryWorldSubtree,
)
from robokudo.types.laundry import LaundryBasketClassName, LaundryClassName

# %% subtree


@dataclass(kw_only=True)
class Subtree(SubtreeInterface):
    """
    Frame after frame of its query, finds a top-down grasp in the world frame on the
    highest top of the laundry in a detected basket, held steady across the frames,
    leaving out the basket's depth points and keeping the fingers clear of its walls;
    keeps the basket as a :class:`LaundryBasket` holding that grasp and the laundry as
    :class:`Cloth` in the semantic digital twin, and offers the grasp as the query's
    result.
    """

    query_stream: QueryStream
    """
    The stream the pipeline continues the query with in its next iteration.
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
        :return: The sequence that starts the stream, detects the baskets and their
            laundry, finds and steadies the grasp in the current frame, records the
            baskets, their laundry and the grasp in the semantic digital twin and
            offers the grasp as the query's result.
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
                StartQueryStream(query_stream=self.query_stream),
                OpenVocabularyObjectDetectionAnnotator(
                    name="LaundryBasketDetection", descriptor=detection_descriptor
                ),
                PlaneAnnotator(name="FloorPlaneDetection"),
                LaundryGraspPoseAnnotator(descriptor=grasp_descriptor),
                SteadyLaundryGraspAnnotator(query_stream=self.query_stream),
                LaundryWorldSubtree(
                    behaviour_name_prefix="TShirtPile"
                ).implementation(),
                LaundryGraspConnector(),
                LaundryGraspResultAnnotator(),
            ]
        )
        return sequence
