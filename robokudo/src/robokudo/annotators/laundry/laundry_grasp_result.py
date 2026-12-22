"""
Answers the query with the grasp on the laundry in each basket, so that a robot can pick
the laundry up.
"""

from __future__ import annotations

# %% Imports
from dataclasses import dataclass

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


@dataclass(kw_only=True, eq=False)
class LaundryGraspResultAnnotator(BaseAnnotator):
    """
    Answers the query with the latest grasp on the laundry of each basket, in the world
    frame.
    """

    def update(self) -> Status:
        """
        Answer the query with a designator per basket a grasp was found on, posed at the
        grasp; with none if no grasp was found.
        """
        designators = []
        for hypothesis in self.get_cas().filter_annotations_by_type(
            type_to_include=ObjectHypothesis
        ):
            grasps = CAS.filter_by_type(
                type_to_include=LaundryGraspAnnotation,
                input_list=hypothesis.annotations,
            )
            if len(grasps) == 0:
                continue
            designators.append(
                ObjectDesignator(
                    pose=[SemDTToRos2Converter.convert(data=grasps[-1].grasp_pose)]
                )
            )
        QueryHandler.send_answer(result=Query.Result(res=designators))
        return Status.SUCCESS
