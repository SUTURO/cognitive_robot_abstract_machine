"""
Driving the hand of the real HSRB through the trajectory action its gripper controller
serves.

.. note:: Importing this module needs ``control_msgs``.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass, field

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.task import Future
from trajectory_msgs.msg import JointTrajectoryPoint

from cramph.data_types import ObservationStateValue
from cramph.node import StatechartNode
from giskardpy.motion_statechart.ros2_nodes.action_servers import ActionServerTask
from giskardpy.motion_statechart.tasks.gripper import (
    MoveFingers,
    MovesGripperToConfiguration,
)
from krrood.patterns.called_positionally import called_positionally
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
    ActionServerTask[
        FollowJointTrajectory,
        FollowJointTrajectory.Goal,
        FollowJointTrajectory.Result,
        FollowJointTrajectory.Feedback,
    ],
    MovesGripperToConfiguration,
):
    """
    Moves the hand motor of the real HSRB to a position through the
    ``control_msgs/FollowJointTrajectory`` action of its gripper controller.
    """

    message_type: type[FollowJointTrajectory] = field(
        default=FollowJointTrajectory, kw_only=True
    )
    """
    The ROS2 action interface type.
    """

    target_position: float
    """
    The position the hand motor is moved to, in radians.
    """

    movement_duration: float = 1.0
    """
    How long the hand takes to reach :attr:`target_position`, in seconds.
    """

    _goal_accepted: bool = field(init=False, default=False)
    """
    Whether the server accepted the goal last sent.
    """

    _done: bool = field(init=False, default=False)
    """
    Whether the server answered the goal last sent, by rejecting it or with a result.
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
        Differs from :meth:`MovesGripperToConfiguration.create_gripper_goal` in moving
        an :class:`~semantic_digital_twin.robots.hsrb.HSRBGripper` through its
        trajectory server, to the position `configuration` gives its hand motor.

        Any other configuration is reached as :meth:`MoveFingers.create_gripper_goal`
        reaches it.
        """
        end_effector = configuration.end_effector
        if not isinstance(end_effector, HSRBGripper):
            return MoveFingers.create_gripper_goal(
                configuration=configuration,
                finger_stall_minimum_time=finger_stall_minimum_time,
                tolerate_finger_stall=tolerate_finger_stall,
            )
        hand_motor = end_effector._world.get_connection_by_name(HSRBJoint.HAND_MOTOR)
        return cls(
            action_topic=HSRBActionServer.GRIPPER_TRAJECTORY.value,
            target_position=configuration.joint_state.target_value(hand_motor),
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
        self._goal_accepted = False
        self._done = False

    @called_positionally
    def goal_response_callback(self, future: Future) -> None:
        """
        Differs from :meth:`ActionServerTask.goal_response_callback` in recording
        whether the server accepted the goal.
        """
        goal_handle = future.result()
        if not goal_handle.accepted:
            logger.error("HSRB hand goal rejected by its trajectory server")
            self._done = True
            return
        self._goal_accepted = True
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    @called_positionally
    def result_callback(self, future: Future) -> None:
        """
        Differs from :meth:`ActionServerTask.result_callback` in marking the goal as
        answered.
        """
        super().result_callback(future=future)
        self._done = True
        logger.info(
            f"HSRB hand trajectory finished with error code "
            f"{self._result.result.error_code}"
        )

    def on_tick(self) -> ObservationStateValue:
        """
        :return: ``TRUE`` once the server reported the hand at the goal or held short of
            it by what it closed on, ``FALSE`` once it rejected the goal or reported any
            other error, and ``UNKNOWN`` until it answered.
        """
        if not self._done:
            return ObservationStateValue.UNKNOWN
        if not self._goal_accepted:
            return ObservationStateValue.FALSE
        if self._result.result.error_code in (
            FollowJointTrajectory.Result.SUCCESSFUL,
            FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED,
        ):
            return ObservationStateValue.TRUE
        return ObservationStateValue.FALSE
