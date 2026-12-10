"""
Offers the grasp on the laundry in a basket as the result of the query streaming it, so
that a robot can pick the laundry up while perception keeps tracking it.
"""

from __future__ import annotations

# %% Imports
from py_trees.common import Status
from robokudo_msgs.action import Query
from robokudo_msgs.msg import ObjectDesignator
from semantic_digital_twin.adapters.ros.msg_converter import SemDTToRos2Converter

from robokudo.annotators.core import BaseAnnotator
from robokudo.cas import CAS
from robokudo.types.laundry import SteadyLaundryGraspAnnotation
from robokudo.utils.query import QueryHandler

# %% annotator


class LaundryGraspResultAnnotator(BaseAnnotator):
    """
    Offers the laundry grasp held steady across the stream's frames, in the world frame,
    as the interim result of the active query.
    """

    def __init__(self, *, name: str = "LaundryGraspResultAnnotator") -> None:
        """
        :param name: The name of the node in the tree.
        """
        super().__init__(name)

    def update(self) -> Status:
        """
        Offer the steady grasp as the query's result, if one is held.
        """
        steady_grasps = CAS.filter_by_type(
            SteadyLaundryGraspAnnotation, self.get_cas().annotations
        )
        if len(steady_grasps) == 0:
            self.feedback_message = "No steady grasp to offer"
            return Status.SUCCESS
        QueryHandler.send_interim_result(
            result=Query.Result(
                res=[
                    ObjectDesignator(
                        pose=[
                            SemDTToRos2Converter.convert(
                                steady_grasps[-1].grasp.grasp_pose
                            )
                        ]
                    )
                ]
            )
        )
        return Status.SUCCESS
