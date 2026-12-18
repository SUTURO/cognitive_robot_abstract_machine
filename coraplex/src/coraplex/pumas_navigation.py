"""
Driving a real robot's base with the Pumas navigation of the lab, which plans its path
on the laser map: as a statechart node, as an action that then turns the base to its
pose, and as the plan transformations that have Pumas drive wherever a plan navigates.

.. note:: Importing this module needs ``pumas_interfaces``, ``rcl_interfaces`` and
    ``rclpy``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from datetime import timedelta
from enum import StrEnum

from pumas_interfaces.action import PumasNav
from typing_extensions import TYPE_CHECKING
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.client import Client
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.task import Future

from coraplex.exceptions import (
    NavigationFailed,
    NavigationGoalNotHeard,
    NavigationGoalRejected,
    NavigationTimedOut,
)
from coraplex.plans.executors import RealRobotPlanExecutor
from coraplex.plans.plan_transformation import PlanTransformation
from coraplex.robot_plans.actions.base import SequentialAction
from coraplex.robot_plans.actions.core.navigation import (
    NavigateAction,
    PathPlanningNavigateAction,
)
from coraplex.robot_plans.mixins import HasPlanarGoalPoseParameter
from cramph.context import ContextExtension
from cramph.data_types import ObservationStateValue
from cramph.node import StatechartNode, SucceedsOnObservingTrue
from giskardpy.motion_statechart.context import ExternalDriveControl
from giskardpy.motion_statechart.graph_node import MotionStatechartNode
from giskardpy.motion_statechart.mixins import HasThresholdParameter
from giskardpy.motion_statechart.monitors.drive_monitors import DriveStandstill
from giskardpy.motion_statechart.ros_context import RosContextExtension
from giskardpy.motion_statechart.tasks.drive_tasks import TurnInPlaceBaseGoal
from krrood.patterns.called_positionally import called_positionally
from krrood.patterns.classproperty import classproperty
from krrood_spatial_math.spatial_types import Point3, Pose
from semantic_digital_twin.adapters.ros.semdt_to_ros2_converters import (
    PoseToRos2StampedConverter,
)
from semantic_digital_twin.world_description.connections import WheeledDrive

if TYPE_CHECKING:
    from geometry_msgs.msg import PoseStamped

# %% the Pumas interface


class PumasAction(StrEnum):
    """
    The actions of the Pumas navigation of the lab.
    """

    NAVIGATE = "/pumas_nav"
    """
    Drives the base to a pose in the map frame, around the obstacles on the laser map,
    turns it to the pose's orientation once there and reports how the drive ended.
    """


class PumasService(StrEnum):
    """
    The services of the Pumas navigation of the lab.
    """

    SET_DRIVING_PARAMETERS = "/simple_move/set_parameters"
    """
    Changes how Pumas follows the path it planned, until Pumas is started again.
    """


class PumasDrivingParameter(StrEnum):
    """
    The parameters :attr:`PumasService.SET_DRIVING_PARAMETERS` changes.
    """

    TURNS_WHILE_ARRIVING = "yaw_correction_omni_behavior"
    """
    Whether the base turns to the orientation of the goal while it drives the last
    stretch to it, sideways if need be, instead of facing the way it travels.
    """


# %% driving with Pumas


@dataclass(eq=False, repr=False, kw_only=True)
class PumasNavigation(SucceedsOnObservingTrue, MotionStatechartNode):
    """
    Has the running Pumas navigation drive the base of :attr:`drive` to
    :attr:`goal_position`, facing the way it travels, and succeeds once Pumas reports
    that the base arrived.

    Giskard leaves :attr:`drive` to Pumas while this node runs. Pumas is kept from
    turning the base while it arrives, see
    :attr:`PumasDrivingParameter.TURNS_WHILE_ARRIVING`, also for goals it is sent later.
    The goal is canceled once this node ends, is reset or is cleaned up before Pumas
    reported how it ended, so the base does not drive on without the statechart.

    .. warning:: The base keeps driving to :attr:`goal_position` while this node is
        paused.
    """

    goal_position: Point3
    """
    Where the base should stand. The root of the world is the map frame Pumas plans in.
    """

    drive: WheeledDrive
    """
    The drive moving the base; Giskard sends it no commands while this node runs.
    """

    arrival_tolerance: float = 0.03
    """
    How far, in meters, the base may stand from :attr:`goal_position` on the floor to
    count as arrived before Pumas was sent the goal; the default is the tolerance Pumas
    arrives within unless the lab configures another.
    """

    timeout: timedelta = timedelta(minutes=3)
    """
    How long, from the start of this node, Pumas may take to listen and the base to
    arrive.
    """

    ros_node: Node = field(init=False)
    """
    The node of the context Pumas is talked to through.
    """

    navigation_client: ActionClient = field(init=False)
    """
    Sends the goal of Pumas to :attr:`PumasAction.NAVIGATE`.
    """

    driving_parameter_client: Client = field(init=False)
    """
    Calls :attr:`PumasService.SET_DRIVING_PARAMETERS`.
    """

    turning_while_arriving_disabled: bool = field(init=False, default=False)
    """
    Whether Pumas was asked, since this node last started, not to turn the base while it
    arrives.
    """

    goal_response: Future | None = field(init=False, default=None)
    """
    Whether Pumas accepted the goal sent since this node last started, once it answered;
    ``None`` while no goal is sent or after it was canceled.
    """

    result_response: Future | None = field(init=False, default=None)
    """
    How the drive to the accepted goal ended, once Pumas reported it; ``None`` until
    Pumas accepted the goal.
    """

    ticks_since_start: int = field(init=False, default=0)
    """
    How often this node was ticked since it last started.
    """

    @classproperty
    def required_context_extensions(cls) -> tuple[type[ContextExtension], ...]:
        """
        :return: The extensions of a motion statechart node, and the ROS node to talk
            to Pumas through and the control of the drives Giskard leaves to Pumas.
        """
        return super().required_context_extensions + (
            RosContextExtension,
            ExternalDriveControl,
        )

    def set_up(self) -> None:
        """
        Does what :meth:`~cramph.node.StatechartNode.set_up` does, then creates
        :attr:`navigation_client` and :attr:`driving_parameter_client`.
        """
        super().set_up()
        self.ros_node = self.context.require_extension(
            extension_type=RosContextExtension
        ).ros_node
        self.navigation_client = ActionClient(
            self.ros_node, PumasNav, PumasAction.NAVIGATE
        )
        self.driving_parameter_client = self.ros_node.create_client(
            SetParameters, PumasService.SET_DRIVING_PARAMETERS
        )

    def on_start(self) -> None:
        """
        Take :attr:`drive` over from Giskard and start counting towards
        :attr:`timeout`.
        """
        self.goal_response = None
        self.result_response = None
        self.turning_while_arriving_disabled = False
        self.ticks_since_start = 0
        self.context.require_extension(
            extension_type=ExternalDriveControl
        ).released_drives.add(self.drive)

    def on_tick(self) -> ObservationStateValue | None:
        """
        Keep Pumas from turning the base while it arrives, send it the goal as soon as
        it listens and succeed once it reports that the base arrived. A base standing
        within :attr:`arrival_tolerance` of the goal before it was sent has arrived.

        :raises NavigationGoalNotHeard: If Pumas does not listen within
            :attr:`timeout`.
        :raises NavigationGoalRejected: If Pumas rejects the goal.
        :raises NavigationFailed: If Pumas reports that the base did not arrive.
        :raises NavigationTimedOut: If the base does not arrive within :attr:`timeout`.
        """
        if (
            self.goal_response is None
            and self.base_distance_to_goal() <= self.arrival_tolerance
        ):
            return ObservationStateValue.TRUE
        if (
            not self.turning_while_arriving_disabled
            and self.driving_parameter_client.service_is_ready()
        ):
            self.disable_turning_while_arriving()
        if self.goal_response is None and self.navigation_client.server_is_ready():
            self.goal_response = self.navigation_client.send_goal_async(
                PumasNav.Goal(goal=self.create_goal_message(), use_arm=False)
            )
        if self.result_response is None and self.goal_response is not None:
            self.request_result_once_goal_is_accepted()
        if self.result_response is not None and self.result_response.done():
            return self.observe_how_the_drive_ended()
        self.ticks_since_start += 1
        elapsed_seconds = self.ticks_since_start * self.context.require_tick_duration()
        if elapsed_seconds < self.timeout.total_seconds():
            return None
        if self.goal_response is None:
            raise NavigationGoalNotHeard(action_name=PumasAction.NAVIGATE)
        raise NavigationTimedOut(
            goal_position=self.goal_position_in_map_frame(), timeout=self.timeout
        )

    def on_end(self) -> None:
        """
        Cancel the goal, see :meth:`cancel_goal`, and give :attr:`drive` back to
        Giskard, see :meth:`give_back_drive`.
        """
        self.cancel_goal()
        self.give_back_drive()

    def on_reset(self) -> None:
        """
        Cancel the goal, see :meth:`cancel_goal`, and give :attr:`drive` back to
        Giskard, see :meth:`give_back_drive`.
        """
        self.cancel_goal()
        self.give_back_drive()

    def cleanup(self) -> None:
        """
        Cancel the goal, see :meth:`cancel_goal`, and give :attr:`drive` back to
        Giskard, see :meth:`give_back_drive`.
        """
        self.cancel_goal()
        self.give_back_drive()

    def goal_position_in_map_frame(self) -> Point3:
        """
        :return: :attr:`goal_position`, expressed in the root frame of the world.
        """
        return self.world.transform(
            target_frame=self.world.root, spatial_object=self.goal_position
        )

    def base_distance_to_goal(self) -> float:
        """
        :return: How far the base stands from :attr:`goal_position` on the floor now,
            in meters.
        """
        map_P_goal = self.goal_position_in_map_frame()
        map_T_base = self.world.compute_forward_kinematics(
            self.world.root, self.drive.child
        )
        return math.hypot(
            float(map_P_goal.x) - float(map_T_base.x),
            float(map_P_goal.y) - float(map_T_base.y),
        )

    def goal_facing_travel_direction(self) -> Pose:
        """
        :return: The pose at :attr:`goal_position` whose x-axis points from where the
            base stands now towards :attr:`goal_position`, in the map frame.
        """
        map_P_goal = self.goal_position_in_map_frame()
        map_T_base = self.world.compute_forward_kinematics(
            self.world.root, self.drive.child
        )
        travel_direction = math.atan2(
            float(map_P_goal.y) - float(map_T_base.y),
            float(map_P_goal.x) - float(map_T_base.x),
        )
        return Pose.from_xyz_rpy(
            x=map_P_goal.x,
            y=map_P_goal.y,
            z=map_P_goal.z,
            yaw=travel_direction,
            reference_frame=self.world.root,
        )

    def create_goal_message(self) -> PoseStamped:
        """
        :return: :meth:`goal_facing_travel_direction`, stamped now.
        """
        message = PoseToRos2StampedConverter.convert(
            self.goal_facing_travel_direction()
        )
        message.header.frame_id = str(self.world.root.name.name)
        message.header.stamp = self.ros_node.get_clock().now().to_msg()
        return message

    def request_result_once_goal_is_accepted(self) -> None:
        """
        Ask Pumas how the drive ends, once it answered :attr:`goal_response`.

        :raises NavigationGoalRejected: If Pumas rejected the goal.
        """
        if not self.goal_response.done():
            return
        goal_handle = self.goal_response.result()
        if not goal_handle.accepted:
            raise NavigationGoalRejected(
                goal_position=self.goal_position_in_map_frame()
            )
        self.result_response = goal_handle.get_result_async()

    def observe_how_the_drive_ended(self) -> ObservationStateValue:
        """
        :return: ``TRUE`` if Pumas reported that the base arrived at the goal.
        :raises NavigationFailed: If Pumas reported any other end of the drive.
        """
        result = self.result_response.result().result
        if result.outcome == PumasNav.Result.OUTCOME_GOAL_REACHED:
            return ObservationStateValue.TRUE
        raise NavigationFailed(
            goal_position=self.goal_position_in_map_frame(),
            outcome=result.outcome,
            explanation=result.message,
        )

    def disable_turning_while_arriving(self) -> None:
        """
        Ask Pumas not to turn the base while it arrives, see
        :attr:`PumasDrivingParameter.TURNS_WHILE_ARRIVING`, without waiting for the
        answer.
        """
        request = SetParameters.Request(
            parameters=[
                Parameter(
                    PumasDrivingParameter.TURNS_WHILE_ARRIVING, value=False
                ).to_parameter_msg()
            ]
        )
        self.driving_parameter_client.call_async(request).add_done_callback(
            self.warn_if_parameter_was_rejected
        )
        self.turning_while_arriving_disabled = True

    @called_positionally
    def warn_if_parameter_was_rejected(self, response: Future) -> None:
        """
        Log a warning if Pumas kept on turning the base while it arrives.

        :param response: The answer of Pumas to :meth:`disable_turning_while_arriving`.
        """
        [result] = response.result().results
        if result.successful:
            return
        self.ros_node.get_logger().warning(
            f"Pumas may turn the base while it arrives: it rejected "
            f"{PumasDrivingParameter.TURNS_WHILE_ARRIVING}: {result.reason}"
        )

    def cancel_goal(self) -> None:
        """
        Have Pumas stop the base and drop the goal sent since this node last started,
        unless it already reported how the drive ended. A goal Pumas has not yet
        accepted is canceled as soon as it is.
        """
        goal_response = self.goal_response
        result_response = self.result_response
        self.goal_response = None
        self.result_response = None
        if goal_response is None:
            return
        if result_response is not None and result_response.done():
            return
        goal_response.add_done_callback(self.cancel_accepted_goal)

    @called_positionally
    def cancel_accepted_goal(self, goal_response: Future) -> None:
        """
        Cancel the goal of `goal_response` if Pumas accepted it.

        :param goal_response: Whether Pumas accepted a goal, once it answered.
        """
        goal_handle = goal_response.result()
        if not goal_handle.accepted:
            return
        goal_handle.cancel_goal_async()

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
class PumasNavigateAction(
    SequentialAction, HasPlanarGoalPoseParameter, HasThresholdParameter
):
    """
    Has the Pumas navigation of the lab drive the robot's base to the position of
    :attr:`planar_goal_pose`, around the obstacles on its laser map. Once the base
    stands still, Giskard turns it on the spot, without driving it, to face the way
    :attr:`planar_goal_pose` does.

    Its threshold holds for the turn, in radians. How close the base comes to the
    position is up to Pumas, see :attr:`PumasNavigation.arrival_tolerance`.
    """

    def create_steps(self) -> list[StatechartNode]:
        goal = self.robot.mobile_base.pose_facing(heading=self.planar_goal_pose)
        return [
            PumasNavigation(goal_position=goal.position, drive=self.robot.drive),
            DriveStandstill(drive=self.robot.drive),
            TurnInPlaceBaseGoal.moving_base_of(
                robot=self.robot, goal_pose=goal, threshold=self.threshold
            ),
        ]


# %% navigating with Pumas


@dataclass(kw_only=True)
class NavigateWithPumas(PlanTransformation[NavigateAction]):
    """
    Puts a :class:`PumasNavigateAction` to the same pose in the place of every
    :class:`~coraplex.robot_plans.actions.core.navigation.NavigateAction` of a plan, so
    that Pumas drives the base instead of Giskard. The tolerance of the turn at the end
    stays the same.
    """

    @called_positionally
    def is_applicable(self, plan_node: NavigateAction) -> bool:
        return True

    @called_positionally
    def apply(self, plan_node: NavigateAction) -> None:
        plan_node.statechart.replace(
            node=plan_node,
            replacement=PumasNavigateAction(
                planar_goal_pose=plan_node.planar_goal_pose,
                threshold=plan_node.threshold,
            ),
        )


@dataclass(kw_only=True)
class PlanPathsWithPumas(PlanTransformation[PathPlanningNavigateAction]):
    """
    Puts a :class:`PumasNavigateAction` to the target of every
    :class:`~coraplex.robot_plans.actions.core.navigation.PathPlanningNavigateAction` of
    a plan in its place, before it plans its path: Pumas plans the path itself, around
    the obstacles on its laser map, and drives it.
    """

    @called_positionally
    def is_applicable(self, plan_node: PathPlanningNavigateAction) -> bool:
        return True

    @called_positionally
    def apply(self, plan_node: PathPlanningNavigateAction) -> None:
        plan_node.statechart.replace(
            node=plan_node,
            replacement=PumasNavigateAction(
                planar_goal_pose=plan_node.planar_goal_pose,
                threshold=plan_node.threshold,
            ),
        )


@dataclass(kw_only=True)
class PumasPlanExecutor(RealRobotPlanExecutor):
    """
    Performs plans on the real robot with Pumas driving the base:
    :attr:`plan_adaptations` is extended by :class:`NavigateWithPumas` and
    :class:`PlanPathsWithPumas`.
    """

    def __post_init__(self) -> None:
        """
        Add :class:`NavigateWithPumas` and :class:`PlanPathsWithPumas` to
        :attr:`plan_adaptations` before the executor is set up.
        """
        self.plan_adaptations = [
            *self.plan_adaptations,
            NavigateWithPumas(),
            PlanPathsWithPumas(),
        ]
        super().__post_init__()
