"""
Driving the hand of the real HSRB through the trajectory action its gripper controller
serves.

.. note:: Importing this module needs ``control_msgs``.
"""

from __future__ import annotations

from dataclasses import dataclass

from coraplex.plans.plan_transformation import ConfigurationTransformation
from coraplex.robot_plans.mixins import OperatesGripper
from giskardpy.motion_statechart.ros2_nodes.hsr_gripper import (
    HSRBGripperTrajectoryTask,
)
from semantic_digital_twin.robots.hsrb import HSRBGripper

# %% driving the HSRB hand through its trajectory server


@dataclass(kw_only=True)
class DriveTheHSRBHandThroughItsTrajectoryServer(
    ConfigurationTransformation[OperatesGripper]
):
    """
    Brings the hand of a real HSRB into its configurations through the trajectory server
    of its gripper controller, since no velocity controller Giskard commands moves it.
    """

    def is_applicable(self, *, plan_node: OperatesGripper) -> bool:
        return any(
            isinstance(end_effector, HSRBGripper)
            for end_effector in plan_node.robot.all_end_effectors
        )

    def apply(self, *, plan_node: OperatesGripper) -> None:
        plan_node.gripper_goal_type = HSRBGripperTrajectoryTask
