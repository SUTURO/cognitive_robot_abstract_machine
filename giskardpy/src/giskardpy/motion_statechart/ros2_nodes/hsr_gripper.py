"""
Driving the hand of the real HSRB through the trajectory action its gripper controller
serves.

.. note:: Importing this module needs ``control_msgs``.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from cramph.node import StatechartNode
from giskardpy.motion_statechart.ros2_nodes.action_servers import ActionServerTask
from giskardpy.motion_statechart.tasks.gripper import (
    MoveFingers,
    MovesGripperToConfiguration,
)
from semantic_digital_twin.datastructures.robots.gripper_configuration import (
    GripperConfiguration,
)
from semantic_digital_twin.robots.hsrb import (
    HSRBActionServer,
    HSRBGripper,
    HSRBJoint,
)

logger = logging.getLogger(__name__)

# %% the hand's trajectory action server task


@dataclass(eq=False, repr=False, kw_only=True)
class HSRBGripperTrajectoryTask(
    ActionServerTask[FollowJointTrajectory],
    MovesGripperToConfiguration,
):
    """
    Moves the hand motor of the real HSRB to a position through the
    ``control_msgs/FollowJointTrajectory`` action of its gripper controller.
    """


    target_position: float
    """
    The position the hand motor is moved to, in radians.
    """

    movement_duration: float = 1.0
    """
    How long the hand takes to reach :attr:`target_position`, in seconds.
    """

    @classmethod
    def create_gripper_goal(
        cls,
        *,
        configuration: GripperConfiguration,
        finger_stall_minimum_time: float | None = None,
        tolerate_finger_stall: bool = False,
    ) -> StatechartNode:
        """
        Moves an :class:`~semantic_digital_twin.robots.hsrb.HSRBGripper` through its
        trajectory server to the position `configuration` gives its hand motor, and
        any other gripper as :meth:`MoveFingers.create_gripper_goal` does.
        """
        end_effector = configuration.end_effector
        if not isinstance(end_effector, HSRBGripper):
            return MoveFingers.create_gripper_goal(
                configuration=configuration,
                finger_stall_minimum_time=finger_stall_minimum_time,
                tolerate_finger_stall=tolerate_finger_stall,
            )
        hand_motor = end_effector._world.get_connection_by_name(name=HSRBJoint.HAND_MOTOR)
        return cls(
            action_topic=HSRBActionServer.GRIPPER_TRAJECTORY.value,
            target_position=configuration.joint_state.target_value(connection=hand_motor),
        )

    def build_action_goal(self) -> None:
        seconds = int(self.movement_duration)
        self._action_goal = FollowJointTrajectory.Goal()
        self._action_goal.trajectory.joint_names = [HSRBJoint.HAND_MOTOR.value]
        self._action_goal.trajectory.points = [
            JointTrajectoryPoint(
                positions=[float(self.target_position)],
                time_from_start=Duration(
                    sec=seconds,
                    nanosec=int((self.movement_duration - seconds) * 1e9),
                ),
            )
        ]

    def is_goal_reached(self, *, result: FollowJointTrajectory.Result) -> bool:
        """
        :return: Whether the server reported the hand at the goal, or held short of it by
            what the hand closed on.
        """
        reached = result.error_code in (
            FollowJointTrajectory.Result.SUCCESSFUL,
            FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED,
        )
        if not reached:
            logger.error(
                f"HSRB hand trajectory failed with error code {result.error_code}"
            )
        return reached
