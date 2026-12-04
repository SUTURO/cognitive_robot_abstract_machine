"""
Driving a real robot's base with the Pumas navigation of the lab, which plans its path
on the laser map: as a node of a motion statechart, as an action, and as the plan
transformation that has Pumas drive wherever a plan navigates.

.. note:: Importing this module needs ``geometry_msgs`` and ``rclpy``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import timedelta
from enum import StrEnum

from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.publisher import Publisher

import krrood.symbolic_math.symbolic_math as sm
from coraplex.exceptions import NavigationGoalNotHeard, NavigationTimedOut
from coraplex.plans.executors import RealRobotPlanExecutor
from coraplex.plans.plan_transformation import PlanTransformation
from coraplex.robot_plans.actions.base import GoalAction
from coraplex.robot_plans.actions.core.navigation import NavigateAction
from coraplex.robot_plans.mixins import HasPlanarGoalPoseParameter
from cramph.context import ContextExtension
from cramph.data_types import ObservationStateValue
from cramph.node import StatechartNode, SucceedsOnObservingTrue
from giskardpy.motion_statechart.context import ExternalDriveControl
from giskardpy.motion_statechart.graph_node import (
    MotionNodeArtifacts,
    MotionStatechartNode,
)
from giskardpy.motion_statechart.ros_context import RosContextExtension
from krrood.patterns.classproperty import classproperty
from krrood_spatial_math.spatial_types import Pose
from semantic_digital_twin.adapters.ros.semdt_to_ros2_converters import (
    PoseToRos2StampedConverter,
)
from semantic_digital_twin.world_description.connections import WheeledDrive

# %% the Pumas interface


class PumasTopic(StrEnum):
    """
    The topics the Pumas navigation of the lab listens on.
    """

    GOAL = "/move_base_simple/goal"
    """
    Where to drive to, a pose in the map frame; RViz's *2D Goal Pose* tool sends there.
    """


# %% driving with Pumas


@dataclass(eq=False, repr=False, kw_only=True)
class PumasNavigation(SucceedsOnObservingTrue, MotionStatechartNode):
    """
    Has the running Pumas navigation drive the base of :attr:`drive` to :attr:`goal`,
    and succeeds once the base stands there.

    Giskard leaves :attr:`drive` to Pumas while this node runs. Pumas reports no
    outcome, so arriving is judged by :attr:`position_threshold` and
    :attr:`orientation_threshold` alone.

    .. warning:: Pumas offers no way to cancel a goal, so the base keeps driving to
        :attr:`goal` if this node ends early or pauses.
    """

    goal: Pose
    """
    Where the base should stand. The root of the world is the map frame Pumas plans in.
    """

    drive: WheeledDrive
    """
    The drive moving the base; Giskard sends it no commands while this node runs.
    """

    position_threshold: float = 0.3
    """
    How far the base may stand from :attr:`goal` on the floor, in meters, to count as
    arrived.
    """

    orientation_threshold: float = 0.1
    """
    How far the base may be turned away from :attr:`goal`, in radians, to count as
    arrived.
    """

    timeout: timedelta = timedelta(minutes=3)
    """
    How long, from the start of this node, Pumas may take to listen and the base to
    arrive.
    """

    ros_node: Node = field(init=False)
    """
    The node of the context the goal is published through.
    """

    goal_publisher: Publisher = field(init=False)
    """
    Publishes :attr:`goal` on :attr:`PumasTopic.GOAL`.
    """

    goal_sent: bool = field(init=False, default=False)
    """
    Whether :attr:`goal` was published since this node last started.
    """

    ticks_since_start: int = field(init=False, default=0)
    """
    How often this node was ticked since it last started.
    """

    @classproperty
    def required_context_extensions(cls) -> tuple[type[ContextExtension], ...]:
        return super().required_context_extensions + (
            RosContextExtension,
            ExternalDriveControl,
        )

    def set_up(self) -> None:
        """
        Does what :meth:`~cramph.node.StatechartNode.set_up` does, then creates
        :attr:`goal_publisher`.
        """
        super().set_up()
        self.ros_node = self.context.require_extension(
            extension_type=RosContextExtension
        ).ros_node
        self.goal_publisher = self.ros_node.create_publisher(
            PoseStamped, PumasTopic.GOAL, 1
        )

    def build_artifacts(self) -> MotionNodeArtifacts:
        """
        Observes whether the base stands within the thresholds of :attr:`goal`.
        """
        map_T_goal = self.goal_in_map_frame()
        map_T_base = self.world.compose_forward_kinematics_expression(
            self.world.root, self.drive.child
        )
        position_error = sm.sqrt(
            (map_T_base.x - map_T_goal.x) ** 2 + (map_T_base.y - map_T_goal.y) ** 2
        )
        orientation_error = map_T_goal.rotation_matrix.rotational_distance(
            map_T_base.rotation_matrix
        )
        return MotionNodeArtifacts(
            observation=sm.trinary_logic_and(
                position_error <= self.position_threshold,
                sm.abs(orientation_error) <= self.orientation_threshold,
            )
        )

    def on_start(self) -> None:
        """
        Take :attr:`drive` over from Giskard and start counting towards
        :attr:`timeout`.
        """
        self.goal_sent = False
        self.ticks_since_start = 0
        self.context.require_extension(
            extension_type=ExternalDriveControl
        ).released_drives.add(self.drive)

    def on_tick(self) -> ObservationStateValue | None:
        """
        Publish :attr:`goal` as soon as Pumas listens; the observation of
        :meth:`build_artifacts` decides whether the base arrived.

        :raises NavigationGoalNotHeard: If Pumas does not listen within
            :attr:`timeout`.
        :raises NavigationTimedOut: If the base does not arrive within :attr:`timeout`.
        """
        if not self.goal_sent and self.goal_publisher.get_subscription_count() > 0:
            self.goal_publisher.publish(self.create_goal_message())
            self.goal_sent = True
        self.ticks_since_start += 1
        elapsed_seconds = self.ticks_since_start * self.context.require_tick_duration()
        if elapsed_seconds < self.timeout.total_seconds():
            return None
        if not self.goal_sent:
            raise NavigationGoalNotHeard(topic=PumasTopic.GOAL)
        raise NavigationTimedOut(goal=self.goal_in_map_frame(), timeout=self.timeout)

    def on_end(self) -> None:
        """
        Give :attr:`drive` back to Giskard, see :meth:`give_back_drive`.
        """
        self.give_back_drive()

    def on_reset(self) -> None:
        """
        Give :attr:`drive` back to Giskard, see :meth:`give_back_drive`.
        """
        self.give_back_drive()

    def cleanup(self) -> None:
        """
        Give :attr:`drive` back to Giskard, see :meth:`give_back_drive`.
        """
        self.give_back_drive()

    def goal_in_map_frame(self) -> Pose:
        """
        :return: :attr:`goal`, expressed in the root frame of the world.
        """
        return self.world.transform(
            target_frame=self.world.root, spatial_object=self.goal
        )

    def create_goal_message(self) -> PoseStamped:
        """
        :return: :attr:`goal` in the map frame, stamped now.
        """
        message = PoseToRos2StampedConverter.convert(self.goal_in_map_frame())
        message.header.frame_id = str(self.world.root.name.name)
        message.header.stamp = self.ros_node.get_clock().now().to_msg()
        return message

    def give_back_drive(self) -> None:
        """
        Let Giskard command :attr:`drive` again. A context without
        :class:`~giskardpy.motion_statechart.context.ExternalDriveControl` never let
        this node take it over, so there is nothing to give back.
        """
        external_drive_control = self.context.get_extension(
            extension_type=ExternalDriveControl
        )
        if external_drive_control is None:
            return
        external_drive_control.released_drives.discard(self.drive)


# %% the Pumas action


@dataclass(eq=False, repr=False, kw_only=True)
class PumasNavigateAction(GoalAction, HasPlanarGoalPoseParameter):
    """
    Has the Pumas navigation of the lab drive the robot's base to
    :attr:`planar_goal_pose`, around the obstacles on its laser map.
    """

    def create_goal(self) -> StatechartNode:
        return PumasNavigation(
            goal=self.robot.mobile_base.pose_facing(heading=self.planar_goal_pose),
            drive=self.robot.drive,
        )


# %% navigating with Pumas


@dataclass(kw_only=True)
class NavigateWithPumas(PlanTransformation[NavigateAction]):
    """
    Puts a :class:`PumasNavigateAction` to the same pose in the place of every
    :class:`~coraplex.robot_plans.actions.core.navigation.NavigateAction` of a plan, so
    that Pumas drives the base instead of Giskard.

    The arrival tolerance of the navigation is given up for the thresholds of
    :class:`PumasNavigation`.
    """

    def is_applicable(self, plan_node: NavigateAction) -> bool:
        return True

    def apply(self, plan_node: NavigateAction) -> None:
        plan_node.statechart.replace(
            node=plan_node,
            replacement=PumasNavigateAction(
                planar_goal_pose=plan_node.planar_goal_pose
            ),
        )


@dataclass(kw_only=True)
class PumasPlanExecutor(RealRobotPlanExecutor):
    """
    Performs plans on the real robot with Pumas driving the base:
    :attr:`plan_adaptations` is extended by :class:`NavigateWithPumas`.
    """

    def __post_init__(self) -> None:
        """
        Add :class:`NavigateWithPumas` to :attr:`plan_adaptations` before the executor
        is set up.
        """
        self.plan_adaptations = [*self.plan_adaptations, NavigateWithPumas()]
        super().__post_init__()
