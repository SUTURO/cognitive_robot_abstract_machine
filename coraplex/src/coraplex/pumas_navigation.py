"""
Driving a real robot's base with the Pumas navigation of the lab, which plans its path
on the laser map: as a statechart node, as an action that turns the base once Pumas
arrived, and as the plan transformation that has Pumas drive wherever a plan navigates.

.. note:: Importing this module needs ``geometry_msgs``, ``std_msgs`` and ``rclpy``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from datetime import timedelta
from enum import StrEnum

from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.publisher import Publisher
from std_msgs.msg import Empty

import krrood.symbolic_math.symbolic_math as sm
from coraplex.exceptions import NavigationGoalNotHeard, NavigationTimedOut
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
from giskardpy.motion_statechart.graph_node import (
    MotionNodeArtifacts,
    MotionStatechartNode,
)
from giskardpy.motion_statechart.ros_context import RosContextExtension
from giskardpy.motion_statechart.tasks.cartesian_tasks import CartesianOrientation
from krrood.patterns.called_positionally import called_positionally
from krrood.patterns.classproperty import classproperty
from krrood_spatial_math.spatial_types import Point3, Pose
from semantic_digital_twin.adapters.ros.semdt_to_ros2_converters import (
    PoseToRos2StampedConverter,
)
from semantic_digital_twin.world_description.connections import WheeledDrive
from semantic_digital_twin.world_description.kinematic_chain import KinematicChain

# %% the Pumas interface


class PumasTopic(StrEnum):
    """
    The topics the Pumas navigation of the lab listens on.
    """

    GOAL = "/move_base_simple/goal"
    """
    Where to drive to, a pose in the map frame; RViz's *2D Goal Pose* tool sends there.
    """

    STOP = "/navigation/stop"
    """
    Stops the base and drops the goal Pumas drives to, on any message.
    """


# %% driving with Pumas


@dataclass(eq=False, repr=False, kw_only=True)
class PumasNavigation(SucceedsOnObservingTrue, MotionStatechartNode):
    """
    Has the running Pumas navigation drive the base of :attr:`drive` to
    :attr:`goal_position`, facing the way it travels, and succeeds once the base stands
    there, however it is turned.

    Giskard leaves :attr:`drive` to Pumas while this node runs. Pumas reports no
    outcome, so arriving is judged by :attr:`position_threshold` alone.

    Pumas is stopped once this node ends, is reset or is cleaned up after it sent its
    goal, so the base does not drive on without the statechart.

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

    position_threshold: float = 0.3
    """
    How far the base may stand from :attr:`goal_position` on the floor, in meters, to
    count as arrived.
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
    Publishes the goal of Pumas on :attr:`PumasTopic.GOAL`.
    """

    stop_publisher: Publisher = field(init=False)
    """
    Publishes on :attr:`PumasTopic.STOP`.
    """

    goal_sent: bool = field(init=False, default=False)
    """
    Whether the goal of Pumas was published since this node last started and Pumas has
    not been stopped since.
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
        :attr:`goal_publisher` and :attr:`stop_publisher`.
        """
        super().set_up()
        self.ros_node = self.context.require_extension(
            extension_type=RosContextExtension
        ).ros_node
        self.goal_publisher = self.ros_node.create_publisher(
            PoseStamped, PumasTopic.GOAL, 1
        )
        self.stop_publisher = self.ros_node.create_publisher(Empty, PumasTopic.STOP, 1)

    def build_artifacts(self) -> MotionNodeArtifacts:
        """
        Observes whether the base stands within :attr:`position_threshold` of
        :attr:`goal_position`.
        """
        map_P_goal = self.goal_position_in_map_frame()
        map_T_base = self.world.compose_forward_kinematics_expression(
            self.world.root, self.drive.child
        )
        position_error = sm.sqrt(
            (map_T_base.x - map_P_goal.x) ** 2 + (map_T_base.y - map_P_goal.y) ** 2
        )
        return MotionNodeArtifacts(
            observation=position_error <= self.position_threshold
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
        Publish the goal of Pumas as soon as Pumas listens, unless the base already
        stands within :attr:`position_threshold` of it; the observation of
        :meth:`build_artifacts` decides whether the base arrived.

        :raises NavigationGoalNotHeard: If Pumas does not listen within
            :attr:`timeout`.
        :raises NavigationTimedOut: If the base does not arrive within :attr:`timeout`.
        """
        # A goal sent while the base already counts as arrived would outrun the stop
        # this node sends when it ends, and Pumas would drive on unstopped.
        if (
            not self.goal_sent
            and self.base_distance_to_goal() > self.position_threshold
            and self.goal_publisher.get_subscription_count() > 0
        ):
            self.goal_publisher.publish(self.create_goal_message())
            self.goal_sent = True
        self.ticks_since_start += 1
        elapsed_seconds = self.ticks_since_start * self.context.require_tick_duration()
        if elapsed_seconds < self.timeout.total_seconds():
            return None
        if not self.goal_sent:
            raise NavigationGoalNotHeard(topic=PumasTopic.GOAL)
        raise NavigationTimedOut(
            goal_position=self.goal_position_in_map_frame(), timeout=self.timeout
        )

    def on_end(self) -> None:
        """
        Stop Pumas, see :meth:`stop_pumas`, and give :attr:`drive` back to Giskard,
        see :meth:`give_back_drive`.
        """
        self.stop_pumas()
        self.give_back_drive()

    def on_reset(self) -> None:
        """
        Stop Pumas, see :meth:`stop_pumas`, and give :attr:`drive` back to Giskard,
        see :meth:`give_back_drive`.
        """
        self.stop_pumas()
        self.give_back_drive()

    def cleanup(self) -> None:
        """
        Stop Pumas, see :meth:`stop_pumas`, and give :attr:`drive` back to Giskard,
        see :meth:`give_back_drive`.
        """
        self.stop_pumas()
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

    def stop_pumas(self) -> None:
        """
        Stop the base and have Pumas drop its goal, if it was sent one since it was last
        stopped.
        """
        if not self.goal_sent:
            return
        self.stop_publisher.publish(Empty())
        self.goal_sent = False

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
class PumasNavigateAction(SequentialAction, HasPlanarGoalPoseParameter):
    """
    Has the Pumas navigation of the lab drive the robot's base to the position of
    :attr:`planar_goal_pose`, around the obstacles on its laser map, and then has
    Giskard turn the base on the spot until it faces the way :attr:`planar_goal_pose`
    does.
    """

    def create_steps(self) -> list[StatechartNode]:
        goal = self.robot.mobile_base.pose_facing(heading=self.planar_goal_pose)
        return [
            PumasNavigation(goal_position=goal.position, drive=self.robot.drive),
            CartesianOrientation(
                kinematic_chain=KinematicChain(
                    root=self.world.root, tip=self.robot.drive.child
                ),
                goal_orientation=goal.rotation_matrix,
            ),
        ]


# %% navigating with Pumas


@dataclass(kw_only=True)
class NavigateWithPumas(PlanTransformation[NavigateAction]):
    """
    Puts a :class:`PumasNavigateAction` to the same pose in the place of every
    :class:`~coraplex.robot_plans.actions.core.navigation.NavigateAction` of a plan, so
    that Pumas drives the base instead of Giskard.

    The arrival tolerance of the navigation is given up for the
    :attr:`~PumasNavigation.position_threshold` of :class:`PumasNavigation` and the
    threshold of the turn on the spot.
    """

    @called_positionally
    def is_applicable(self, plan_node: NavigateAction) -> bool:
        return True

    @called_positionally
    def apply(self, plan_node: NavigateAction) -> None:
        plan_node.statechart.replace(
            node=plan_node,
            replacement=PumasNavigateAction(
                planar_goal_pose=plan_node.planar_goal_pose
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
                planar_goal_pose=plan_node.planar_goal_pose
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
