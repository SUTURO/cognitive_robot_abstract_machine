"""
Answers the query with the grasp on the laundry in each basket, so that a robot can pick
the laundry up.
"""

from __future__ import annotations

# %% Imports
from py_trees.common import Status
from robokudo_msgs.action import Query
from robokudo_msgs.msg import ObjectDesignator
from semantic_digital_twin.adapters.ros.msg_converter import SemDTToRos2Converter

from robokudo.annotators.core import BaseAnnotator
from robokudo.cas import CAS
from robokudo.types.laundry import LaundryGraspAnnotation
from robokudo.types.scene import ObjectHypothesis
from robokudo.utils.query import QueryHandler

# %% annotator


class LaundryGraspResultAnnotator(BaseAnnotator):
    """
    Answers the query with the latest grasp on the laundry of each basket, in the world
    frame, the grasp :class:`LaundryGraspConnector` records as the laundry's pinch.
    """

    def __init__(self, *, name: str = "LaundryGraspResultAnnotator") -> None:
        """
        :param name: The name of the node in the tree.
        """
        super().__init__(name)

    def update(self) -> Status:
        """
        Answer the query with a designator per basket a grasp was found on, posed at the
        grasp; with none if no grasp was found.
        """
        designators = []
        for hypothesis in self.get_cas().filter_annotations_by_type(ObjectHypothesis):
            grasps = CAS.filter_by_type(LaundryGraspAnnotation, hypothesis.annotations)
            if len(grasps) == 0:
                continue
            designators.append(
                ObjectDesignator(
                    pose=[SemDTToRos2Converter.convert(grasps[-1].grasp_pose)]
                )
            )
        QueryHandler.send_answer(Query.Result(res=designators))
        return Status.SUCCESS
