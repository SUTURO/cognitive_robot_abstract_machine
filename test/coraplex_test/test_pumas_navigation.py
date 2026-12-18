"""
Tests of driving the base with the Pumas navigation of the lab: the statechart node
talking to Pumas, the action creating it and the plan transformation putting it in the
place of a navigation.
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass, field
from datetime import timedelta

import pytest
from geometry_msgs.msg import PoseStamped
from pumas_interfaces.action import PumasNav
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.task import Future
from typing_extensions import Callable

from coraplex.exceptions import (
    NavigationFailed,
    NavigationGoalNotHeard,
    NavigationGoalRejected,
    NavigationTimedOut,
)
from coraplex.pumas_navigation import (
    NavigateWithPumas,
    PlanPathsWithPumas,
    PumasAction,
    PumasDrivingParameter,
    PumasNavigateAction,
    PumasNavigation,
    PumasPlanExecutor,
    PumasService,
)
from coraplex.robot_plans.actions.base import SequentialAction
from coraplex.robot_plans.actions.composite.facing import NavigateAndLookAtAction
from coraplex.robot_plans.actions.core.navigation import (
    FaceAtAction,
    LookAtWhileDrivingAction,
    NavigateAction,
    PathPlanningNavigateAction,
)
from cramph.composites import Sequence
from cramph.context import StatechartContext
from cramph.data_types import LifeCycleValue
from cramph.executor import StatechartExecutor, TickingExecutorExtension
from cramph.node import EndStatechart, StatechartNode
from cramph.statechart import Statechart
from giskardpy.motion_control import MotionControl
from giskardpy.motion_statechart.context import ExternalDriveControl
from giskardpy.motion_statechart.monitors.drive_monitors import DriveStandstill
from giskardpy.motion_statechart.ros_context import RosNodeAccess
from giskardpy.motion_statechart.tasks.drive_tasks import TurnInPlaceBaseGoal
from krrood.patterns.called_positionally import called_positionally
from krrood_spatial_math.spatial_types import Point3, Pose, Pose2D
from semantic_digital_twin.adapters.world_entity_kwargs_tracker import (
    WorldEntityWithIDKwargsTracker,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import OmniDrive
from semantic_digital_twin.world_description.world_entity import Body
from ..plan_running import run_plan, statechart_of

# %% an action navigating as one of its steps


@dataclass(eq=False, repr=False, kw_only=True)
class NavigatesToTwoPoses(SequentialAction):
    """
    Navigates to :attr:`first_pose` and then to :attr:`second_pose`, with navigations it
    creates only when it expands.
    """

    first_pose: Pose2D
    """
    Where the base navigates to first.
    """

    second_pose: Pose2D
    """
    Where the base navigates to afterwards.
    """

    def create_steps(self) -> list[StatechartNode]:
        return [
            NavigateAction(planar_goal_pose=self.first_pose),
            NavigateAction(planar_goal_pose=self.second_pose),
        ]


# %% a base Pumas drives


def build_map_with_base() -> World:
    """
    :return: A world whose root is the map, holding a base on an omnidirectional drive.
    """
    world = World()
    with world.modify_world():
        world.add_connection(
            OmniDrive.create_with_dofs(
                world=world,
                parent=Body(name=PrefixedName("map")),
                child=Body(name=PrefixedName("base_footprint")),
                name=PrefixedName("base_drive"),
            )
        )
    return world


def drive_of(world: World) -> OmniDrive:
    """
    :return: The drive of the world :func:`build_map_with_base` built.
    """
    [drive] = world.get_connections_by_type(OmniDrive)
    return drive


def goal_position_in(world: World) -> Point3:
    """
    :return: A goal position for the base, away from where it starts.
    """
    return Point3(x=1.0, y=2.0, reference_frame=world.root)


def compile_navigation(
    *, ros_node, world: World, navigation: PumasNavigation
) -> StatechartExecutor:
    """
    Compile a statechart that ends once `navigation` succeeded, in an executor with a
    ROS node and an :class:`ExternalDriveControl`, as Giskard runs it.
    """
    executor = StatechartExecutor(
        context=StatechartContext.with_extensions(
            world=world, extensions=[ExternalDriveControl()]
        ),
        extensions=[RosNodeAccess(ros_node=ros_node), MotionControl()],
    )
    statechart = Statechart(context=executor.context)
    statechart.add_node(node=navigation)
    statechart.add_node(node=EndStatechart.when_true(node=navigation))
    executor.compile(statechart=statechart)
    return executor


def released_drives(executor: StatechartExecutor) -> set[OmniDrive]:
    """
    :return: The drives Giskard leaves to another controller in `executor`.
    """
    return executor.context.require_extension(
        extension_type=ExternalDriveControl
    ).released_drives


def wait_until(condition: Callable[[], bool]) -> None:
    """
    Wait, in real time, until `condition` holds, or at most 5 seconds.
    """
    deadline = time.monotonic() + 5.0
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.01)


def wait_until_pumas_listens(navigation: PumasNavigation) -> None:
    """
    Wait, in real time, until the server of :attr:`PumasAction.NAVIGATE` was discovered.
    """
    assert navigation.navigation_client.wait_for_server(timeout_sec=5.0)


def place_base_at(world: World, pose: Pose) -> None:
    """
    Put the base of `world` at `pose`, as tf reports it on the real robot.
    """
    drive = drive_of(world)
    world.state[drive.x.id].position = float(pose.x)
    world.state[drive.y.id].position = float(pose.y)
    world.state[drive.yaw.id].position = float(pose.yaw)
    world.notify_state_change()


# %% a stand-in for Pumas


@dataclass(kw_only=True)
class AnswersNavigationGoals:
    """
    Offers :attr:`PumasAction.NAVIGATE` on :attr:`ros_node`, as Pumas does, and ends
    each drive only once :meth:`end_drive` is called or the drive is canceled.
    """

    ros_node: Node
    """
    The node the action server is offered on.
    """

    accepts_goals: bool = True
    """
    Whether goals are accepted or rejected.
    """

    goals: list[PumasNav.Goal] = field(init=False, default_factory=list)
    """
    Every goal received, in the order it arrived.
    """

    cancel_requests: int = field(init=False, default=0)
    """
    How often a drive was asked to be canceled.
    """

    drive_ends: list[Future] = field(init=False, default_factory=list)
    """
    For every goal received, the outcome its drive ends with, once it ended.
    """

    server: ActionServer = field(init=False)
    """
    The action server Pumas offers.
    """

    def __post_init__(self) -> None:
        """
        Offer the action server.
        """
        self.server = ActionServer(
            self.ros_node,
            PumasNav,
            PumasAction.NAVIGATE,
            execute_callback=self.drive,
            goal_callback=self.answer_goal,
            cancel_callback=self.accept_cancel_request,
        )

    @called_positionally
    def answer_goal(self, goal: PumasNav.Goal) -> GoalResponse:
        """
        :return: Whether `goal` is driven to, as :attr:`accepts_goals` says.
        """
        return GoalResponse.ACCEPT if self.accepts_goals else GoalResponse.REJECT

    @called_positionally
    async def drive(self, goal_handle: ServerGoalHandle) -> PumasNav.Result:
        """
        Note the goal of `goal_handle` and end its drive once it is told how.

        :return: The result Pumas reports.
        """
        self.goals.append(goal_handle.request)
        drive_end = Future()
        self.drive_ends.append(drive_end)
        outcome = await drive_end
        if outcome == PumasNav.Result.OUTCOME_CANCELED:
            goal_handle.canceled()
            return PumasNav.Result(outcome=outcome)
        # The action names its successful outcomes first, its failed ones from 10 on.
        success = outcome < PumasNav.Result.OUTCOME_NO_PATH
        if success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return PumasNav.Result(success=success, outcome=outcome, message="stand-in")

    @called_positionally
    def accept_cancel_request(self, cancel_request: ServerGoalHandle) -> CancelResponse:
        """
        Note the request and end the drive running as canceled.
        """
        self.cancel_requests += 1
        self.drive_ends[-1].set_result(PumasNav.Result.OUTCOME_CANCELED)
        return CancelResponse.ACCEPT

    def end_drive(self, *, outcome: int) -> None:
        """
        End the drive to the latest goal with `outcome`.
        """
        self.drive_ends[-1].set_result(outcome)

    def has_running_drive(self) -> bool:
        """
        :return: Whether the drive to the latest goal still runs.
        """
        return bool(self.drive_ends) and not self.drive_ends[-1].done()


def sent_goal_pose(pumas: AnswersNavigationGoals) -> PoseStamped:
    """
    :return: The pose of the only goal `pumas` received, once it arrived.
    """
    wait_until(lambda: pumas.goals)
    [goal] = pumas.goals
    return goal.goal


# %% a base that Pumas drives and that rolls out


@dataclass(kw_only=True)
class DrivesAndRollsOut(TickingExecutorExtension):
    """
    Drives the base of :attr:`drive` straight to the goal :attr:`pumas` received while
    Giskard leaves the drive to Pumas, ends the drive as arrived there, and lets the
    base roll on evenly slower once Giskard has it back.
    """

    pumas: AnswersNavigationGoals
    """
    The stand-in for Pumas whose goals are driven to.
    """

    drive: OmniDrive
    """
    The drive moved.
    """

    speed: float = 0.2
    """
    How fast Pumas drives, in meters per second.
    """

    roll_out_duration: timedelta = timedelta(milliseconds=500)
    """
    How long the base rolls on after Giskard has the drive back.
    """

    seconds_left_to_roll: float = field(init=False, default=0.0)
    """
    How long the base still rolls.
    """

    poses_once_given_back: list[Pose] = field(init=False, default_factory=list)
    """
    The pose of the base after every tick Giskard had the drive back in.
    """

    poses_while_rolling_out: list[Pose] = field(init=False, default_factory=list)
    """
    Those of :attr:`poses_once_given_back` at which the base still rolled.
    """

    def after_tick(self, *, executor: StatechartExecutor) -> None:
        """
        Unlike :meth:`TickingExecutorExtension.after_tick`, move the base: towards the
        goal while Pumas has the drive, and on along the x-axis while it rolls out, and
        record its poses once Giskard has the drive back.
        """
        is_released = self.drive in released_drives(executor)
        if is_released:
            self.drive_towards_goal(executor=executor)
            return
        if self.seconds_left_to_roll > 0:
            self.roll_on(executor=executor)
            self.poses_while_rolling_out.append(self.drive.child.global_pose)
        self.poses_once_given_back.append(self.drive.child.global_pose)

    def drive_towards_goal(self, *, executor: StatechartExecutor) -> None:
        """
        Move the base one tick towards the latest goal, and end the drive once it stands
        there.
        """
        if not self.pumas.has_running_drive():
            return
        world = executor.context.world
        goal = self.pumas.goals[-1].goal.pose.position
        parent_P_goal = world.transform(
            target_frame=self.drive.parent,
            spatial_object=Point3(x=goal.x, y=goal.y, reference_frame=world.root),
        )
        state = world.state
        offset_x = float(parent_P_goal.x) - state[self.drive.x.id].position
        offset_y = float(parent_P_goal.y) - state[self.drive.y.id].position
        distance = math.hypot(offset_x, offset_y)
        step = min(distance, self.speed * executor.context.require_tick_duration())
        if distance > 0:
            state[self.drive.x.id].position += offset_x / distance * step
            state[self.drive.y.id].position += offset_y / distance * step
            world.notify_state_change()
        if step == distance:
            self.seconds_left_to_roll = self.roll_out_duration.total_seconds()
            self.pumas.end_drive(outcome=PumasNav.Result.OUTCOME_GOAL_REACHED)

    def roll_on(self, *, executor: StatechartExecutor) -> None:
        """
        Move the base one tick on along the x-axis, slower the longer it rolled.
        """
        duration = self.roll_out_duration.total_seconds()
        tick_duration = executor.context.require_tick_duration()
        speed = self.speed * self.seconds_left_to_roll / duration
        world = executor.context.world
        world.state[self.drive.x.id].position += speed * tick_duration
        world.notify_state_change()
        self.seconds_left_to_roll -= tick_duration


# %% talking to Pumas


def test_pumas_is_sent_the_goal_in_the_map_frame(rclpy_node):
    """
    Pumas receives the goal once, in the frame of the root of the world.
    """
    world = build_map_with_base()
    goal_position = goal_position_in(world)
    pumas = AnswersNavigationGoals(ros_node=rclpy_node)
    navigation = PumasNavigation(goal_position=goal_position, drive=drive_of(world))
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    wait_until_pumas_listens(navigation)

    executor.tick()
    sent = sent_goal_pose(pumas)

    assert sent.header.frame_id == str(world.root.name.name)
    assert (sent.pose.position.x, sent.pose.position.y) == pytest.approx(
        (float(goal_position.x), float(goal_position.y))
    )


def test_pumas_is_sent_a_goal_facing_the_way_the_base_travels(rclpy_node):
    """
    The goal Pumas receives faces from where the base stands towards the goal position,
    so Pumas has no reason to turn the base before it arrives.
    """
    world = build_map_with_base()
    goal_position = goal_position_in(world)
    pumas = AnswersNavigationGoals(ros_node=rclpy_node)
    navigation = PumasNavigation(goal_position=goal_position, drive=drive_of(world))
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    wait_until_pumas_listens(navigation)

    executor.tick()
    sent = sent_goal_pose(pumas)

    orientation = sent.pose.orientation
    sent_yaw = 2 * math.atan2(orientation.z, orientation.w)
    assert sent_yaw == pytest.approx(
        math.atan2(float(goal_position.y), float(goal_position.x))
    )


def test_pumas_is_not_sent_the_goal_when_the_base_already_stands_there(rclpy_node):
    """
    A base already standing within the arrival tolerance of the goal position has
    arrived without Pumas being sent the goal.
    """
    world = build_map_with_base()
    goal_position = goal_position_in(world)
    navigation = PumasNavigation(goal_position=goal_position, drive=drive_of(world))
    place_base_at(
        world,
        Pose.from_xyz_rpy(
            x=float(goal_position.x) + navigation.arrival_tolerance / 2,
            y=goal_position.y,
            reference_frame=world.root,
        ),
    )
    pumas = AnswersNavigationGoals(ros_node=rclpy_node)
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    wait_until_pumas_listens(navigation)

    executor.tick_until_end(timeout=10)
    wait_until(lambda: pumas.goals)

    assert navigation.life_cycle_state == LifeCycleValue.SUCCEEDED
    assert pumas.goals == []


def test_giskard_leaves_the_drive_to_pumas_while_it_drives(rclpy_node):
    """
    A running navigation has Giskard leave the drive alone.
    """
    world = build_map_with_base()
    navigation = PumasNavigation(
        goal_position=goal_position_in(world), drive=drive_of(world)
    )

    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )

    assert navigation.life_cycle_state == LifeCycleValue.RUNNING
    assert released_drives(executor) == {drive_of(world)}


def start_drive(
    *, rclpy_node, world: World, timeout: timedelta = PumasNavigation.timeout
) -> tuple[AnswersNavigationGoals, PumasNavigation, StatechartExecutor]:
    """
    Have a navigation send its goal to a stand-in for Pumas.

    :return: The stand-in, once its drive runs, the navigation and its executor.
    """
    pumas = AnswersNavigationGoals(ros_node=rclpy_node)
    navigation = PumasNavigation(
        goal_position=goal_position_in(world), drive=drive_of(world), timeout=timeout
    )
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    wait_until_pumas_listens(navigation)
    executor.tick()
    wait_until(lambda: navigation.goal_response.done())
    executor.tick()
    wait_until(pumas.has_running_drive)
    return pumas, navigation, executor


def end_drive(
    *, pumas: AnswersNavigationGoals, navigation: PumasNavigation, outcome: int
) -> None:
    """
    Have `pumas` end its drive with `outcome`, and wait until `navigation` heard it.
    """
    pumas.end_drive(outcome=outcome)
    wait_until(lambda: navigation.result_response.done())


def test_the_drive_is_given_back_once_pumas_reports_the_base_arrived(rclpy_node):
    """
    Pumas reporting that the base arrived ends the navigation and gives the drive back
    to Giskard.
    """
    world = build_map_with_base()
    pumas, navigation, executor = start_drive(rclpy_node=rclpy_node, world=world)

    end_drive(
        pumas=pumas,
        navigation=navigation,
        outcome=PumasNav.Result.OUTCOME_GOAL_REACHED,
    )
    executor.tick_until_end(timeout=1_000)

    assert navigation.life_cycle_state == LifeCycleValue.SUCCEEDED
    assert released_drives(executor) == set()


def test_the_navigation_waits_for_pumas_at_the_goal_position(rclpy_node):
    """
    A base standing at the goal position while Pumas still drives, as when it turns the
    base at the end, keeps the navigation running.
    """
    world = build_map_with_base()
    goal_position = goal_position_in(world)
    pumas, navigation, executor = start_drive(rclpy_node=rclpy_node, world=world)

    place_base_at(
        world,
        Pose.from_xyz_rpy(
            x=goal_position.x, y=goal_position.y, reference_frame=world.root
        ),
    )
    for _ in range(10):
        executor.tick()

    assert navigation.life_cycle_state == LifeCycleValue.RUNNING
    assert pumas.has_running_drive()


@pytest.mark.parametrize(
    "outcome",
    [
        PumasNav.Result.OUTCOME_NO_PATH,
        PumasNav.Result.OUTCOME_GOAL_RELAXED,
        PumasNav.Result.OUTCOME_GOAL_RELOCATED,
        PumasNav.Result.OUTCOME_PREEMPTED,
    ],
)
def test_the_navigation_raises_when_pumas_did_not_arrive(rclpy_node, outcome):
    """
    Any end of the drive other than arriving at the goal makes the navigation raise with
    the outcome Pumas reported, also where Pumas counts it as a success.
    """
    world = build_map_with_base()
    pumas, navigation, executor = start_drive(rclpy_node=rclpy_node, world=world)

    end_drive(pumas=pumas, navigation=navigation, outcome=outcome)
    with pytest.raises(NavigationFailed) as raised:
        executor.tick_until_end(timeout=1_000)

    assert raised.value.outcome == outcome


def test_the_navigation_raises_when_pumas_rejects_the_goal(rclpy_node):
    """
    A goal Pumas rejects makes the navigation raise.
    """
    world = build_map_with_base()
    AnswersNavigationGoals(ros_node=rclpy_node, accepts_goals=False)
    navigation = PumasNavigation(
        goal_position=goal_position_in(world), drive=drive_of(world)
    )
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    wait_until_pumas_listens(navigation)

    executor.tick()
    wait_until(navigation.goal_response.done)
    with pytest.raises(NavigationGoalRejected):
        executor.tick_until_end(timeout=1_000)


def test_pumas_is_not_canceled_once_it_reported_the_base_arrived(rclpy_node):
    """
    A drive Pumas ended as arrived is not canceled when the navigation ends.
    """
    world = build_map_with_base()
    pumas, navigation, executor = start_drive(rclpy_node=rclpy_node, world=world)

    end_drive(
        pumas=pumas,
        navigation=navigation,
        outcome=PumasNav.Result.OUTCOME_GOAL_REACHED,
    )
    executor.tick_until_end(timeout=1_000)
    executor.statechart.cleanup_nodes()
    wait_until(lambda: pumas.cancel_requests > 0)

    assert pumas.cancel_requests == 0


def test_pumas_is_canceled_when_the_statechart_is_cleaned_up_before_arriving(
    rclpy_node,
):
    """
    A statechart cleaned up while the base is still on its way, as when its goal is
    canceled, cancels the drive of Pumas once.
    """
    world = build_map_with_base()
    pumas, navigation, executor = start_drive(rclpy_node=rclpy_node, world=world)

    executor.statechart.cleanup_nodes()
    wait_until(lambda: not pumas.has_running_drive())

    assert pumas.cancel_requests == 1


def test_the_navigation_raises_when_pumas_does_not_listen(rclpy_node):
    """
    Without Pumas listening, the navigation raises once its timeout passed.
    """
    world = build_map_with_base()
    navigation = PumasNavigation(
        goal_position=goal_position_in(world),
        drive=drive_of(world),
        timeout=timedelta(seconds=0),
    )
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    # The server of an earlier test can stay discovered for a moment after it is gone.
    wait_until(lambda: not navigation.navigation_client.server_is_ready())

    with pytest.raises(NavigationGoalNotHeard) as raised:
        executor.tick_until_end(timeout=10)

    assert raised.value.action_name == PumasAction.NAVIGATE


def test_the_navigation_raises_when_the_base_does_not_arrive(rclpy_node):
    """
    A drive Pumas does not end makes the navigation raise once its timeout passed.
    """
    world = build_map_with_base()
    _, _, executor = start_drive(
        rclpy_node=rclpy_node, world=world, timeout=timedelta(seconds=1)
    )

    with pytest.raises(NavigationTimedOut):
        executor.tick_until_end(timeout=1_000)


def test_a_navigation_reaches_giskard_unchanged():
    """
    The navigation keeps its goal and drive through the JSON sent to Giskard.
    """
    world = build_map_with_base()
    goal_position = goal_position_in(world)
    statechart = Statechart(context=StatechartContext(world=world))
    statechart.add_node(
        node=PumasNavigation(goal_position=goal_position, drive=drive_of(world))
    )

    copy = Statechart.from_json(
        data=json.loads(json.dumps(statechart.to_json())),
        context=StatechartContext(world=world),
        **WorldEntityWithIDKwargsTracker.from_world(world).create_kwargs(),
    )

    [navigation] = copy.nodes
    assert navigation.drive is drive_of(world)
    assert (
        float(navigation.goal_position.x),
        float(navigation.goal_position.y),
    ) == pytest.approx((float(goal_position.x), float(goal_position.y)))


# %% keeping Pumas from turning the base while it arrives


def answer_parameter_requests(ros_node, *, successful: bool) -> list[Parameter]:
    """
    Offer :attr:`PumasService.SET_DRIVING_PARAMETERS`, as Pumas does.

    :param successful: Whether the parameters are accepted.
    :return: The list every parameter asked for is appended to.
    """
    requested = []

    def answer(
        request: SetParameters.Request, response: SetParameters.Response
    ) -> SetParameters.Response:
        """
        Note the parameters and answer for each of them.
        """
        requested.extend(map(Parameter.from_parameter_msg, request.parameters))
        response.results = [SetParametersResult(successful=successful)]
        return response

    ros_node.create_service(SetParameters, PumasService.SET_DRIVING_PARAMETERS, answer)
    return requested


@pytest.mark.parametrize("successful", [True, False])
def test_pumas_is_kept_from_turning_the_base_while_it_arrives(rclpy_node, successful):
    """
    Pumas is asked once not to turn the base on the last stretch, and is sent its goal
    whatever it answers.
    """
    world = build_map_with_base()
    pumas = AnswersNavigationGoals(ros_node=rclpy_node)
    requested = answer_parameter_requests(rclpy_node, successful=successful)
    navigation = PumasNavigation(
        goal_position=goal_position_in(world), drive=drive_of(world)
    )
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    wait_until_pumas_listens(navigation)
    assert navigation.driving_parameter_client.wait_for_service(timeout_sec=5.0)

    for _ in range(3):
        executor.tick()
    wait_until(lambda: requested and pumas.goals)

    [parameter] = requested
    assert parameter.name == PumasDrivingParameter.TURNS_WHILE_ARRIVING
    assert parameter.value is False
    assert len(pumas.goals) == 1


# %% the action


def test_the_action_has_pumas_drive_to_the_position_before_the_base_turns(
    hsr_apartment_context,
):
    """
    The action first has Pumas drive the robot's drive to the position of its pose,
    waits for the base to stand still, and only then has Giskard turn it in place.
    """
    world, robot, extensions = hsr_apartment_context
    planar_goal_pose = Pose2D.from_xy_yaw(
        x=1.0, y=0.5, yaw=0.3, reference_frame=world.root
    )
    action = PumasNavigateAction(planar_goal_pose=planar_goal_pose, threshold=0.02)
    executor = PumasPlanExecutor(
        context=StatechartContext.with_extensions(world=world, extensions=extensions)
    )

    executor.prepare(statechart_of(executor, action))

    navigation, standstill, turn = action.nodes
    expected_goal = robot.mobile_base.pose_facing(heading=planar_goal_pose)
    assert isinstance(navigation, PumasNavigation)
    assert navigation.drive is robot.drive
    assert [
        float(navigation.goal_position.x),
        float(navigation.goal_position.y),
    ] == pytest.approx([float(expected_goal.x), float(expected_goal.y)])
    assert isinstance(standstill, DriveStandstill)
    assert standstill.drive is robot.drive
    assert isinstance(turn, TurnInPlaceBaseGoal)
    assert turn.threshold == action.threshold
    assert turn.goal_pose.to_np() == pytest.approx(expected_goal.to_np())


def test_the_base_turns_on_the_spot_once_it_stands_at_the_position(
    hsr_apartment_context, rclpy_node
):
    """
    A base already standing at the position of the action's pose, turned away from it,
    keeps its position while Giskard turns it until it faces the way the pose does.
    """
    world, robot, extensions = hsr_apartment_context
    start = robot.drive.child.global_pose
    planar_goal_pose = Pose2D.from_xy_yaw(
        x=start.x, y=start.y, yaw=float(start.yaw) + 1.0, reference_frame=world.root
    )
    action = PumasNavigateAction(planar_goal_pose=planar_goal_pose)

    run_plan(action, [*extensions, ExternalDriveControl()], ros_node=rclpy_node)

    expected_goal = robot.mobile_base.pose_facing(heading=planar_goal_pose)
    end = robot.drive.child.global_pose
    assert [float(end.x), float(end.y)] == pytest.approx(
        [float(start.x), float(start.y)], abs=1e-3
    )
    assert float(end.yaw) == pytest.approx(
        float(expected_goal.yaw), abs=action.threshold
    )


def run_after_pumas_drove(
    actions: list[StatechartNode], *, hsr_apartment_context, ros_node
) -> DrivesAndRollsOut:
    """
    Run `actions` with a base that Pumas drives and that rolls out afterwards.

    :return: What moved the base, with the poses the base had afterwards.
    """
    _, robot, extensions = hsr_apartment_context
    pumas_drive = DrivesAndRollsOut(
        pumas=AnswersNavigationGoals(ros_node=ros_node), drive=robot.drive
    )
    run_plan(
        Sequence(nodes=actions),
        [*extensions, ExternalDriveControl()],
        ros_node=ros_node,
        extensions=[pumas_drive],
    )
    return pumas_drive


def test_the_base_turns_only_once_it_stopped_where_pumas_drove_it(
    hsr_apartment_context, rclpy_node
):
    """
    A base that rolls out after Pumas drove it does not turn while it rolls, is not
    driven back afterwards, and ends facing the way the pose does.
    """
    world, robot, _ = hsr_apartment_context
    start = robot.drive.child.global_pose
    planar_goal_pose = Pose2D.from_xy_yaw(
        x=float(start.x) + 0.6,
        y=start.y,
        yaw=float(start.yaw) + 1.0,
        reference_frame=world.root,
    )
    action = PumasNavigateAction(planar_goal_pose=planar_goal_pose)

    pumas_drive = run_after_pumas_drove(
        [action], hsr_apartment_context=hsr_apartment_context, ros_node=rclpy_node
    )

    rolled_out = pumas_drive.poses_while_rolling_out
    assert rolled_out
    assert [float(pose.yaw) for pose in rolled_out] == pytest.approx(
        [float(start.yaw)] * len(rolled_out), abs=1e-3
    )
    goal = robot.mobile_base.pose_facing(heading=planar_goal_pose)
    end = robot.drive.child.global_pose
    assert [float(end.x), float(end.y)] == pytest.approx(
        [float(rolled_out[-1].x), float(rolled_out[-1].y)], abs=1e-3
    )
    assert float(end.yaw) == pytest.approx(float(goal.yaw), abs=action.threshold)


def test_facing_a_target_never_drives_a_rolling_base_back(
    hsr_apartment_context, rclpy_node
):
    """
    A base that still rolls when it starts to turn towards a target is not driven back
    to where it was when the turn started.
    """
    world, robot, _ = hsr_apartment_context
    start = robot.drive.child.global_pose
    navigation = PumasNavigation(
        goal_position=Point3(
            x=float(start.x) + 0.6, y=start.y, reference_frame=world.root
        ),
        drive=robot.drive,
    )
    face_at = FaceAtAction(
        look_target=Pose.from_xyz_rpy(
            x=float(start.x) + 0.6, y=float(start.y) + 3, reference_frame=world.root
        )
    )

    pumas_drive = run_after_pumas_drove(
        [navigation, face_at],
        hsr_apartment_context=hsr_apartment_context,
        ros_node=rclpy_node,
    )

    positions = [float(pose.x) for pose in pumas_drive.poses_once_given_back]
    assert positions[-1] == pytest.approx(max(positions), abs=1e-3)


# %% the plan transformation


def test_a_navigation_of_a_plan_is_driven_by_pumas(hsr_apartment_context):
    """
    The Pumas executor puts a Pumas action in the place of a navigation.
    """
    world, robot, extensions = hsr_apartment_context
    planar_goal_pose = Pose2D.from_xy_yaw(
        x=1.0, y=0.5, yaw=0.3, reference_frame=world.root
    )
    plan = Sequence(
        nodes=[NavigateAction(planar_goal_pose=planar_goal_pose, threshold=0.02)]
    )
    executor = PumasPlanExecutor(
        context=StatechartContext.with_extensions(
            world=world,
            extensions=extensions,
        )
    )

    executor.prepare(statechart_of(executor, plan))

    [pumas_navigation] = plan.nodes
    assert isinstance(pumas_navigation, PumasNavigateAction)
    assert pumas_navigation.planar_goal_pose is planar_goal_pose
    assert pumas_navigation.threshold == 0.02
    assert executor.statechart.get_nodes_by_type(node_type=NavigateAction) == []


def test_the_navigations_an_action_creates_are_driven_by_pumas(hsr_apartment_context):
    """
    The Pumas executor also puts a Pumas action in the place of the navigations an
    action creates when it expands.
    """
    world, robot, extensions = hsr_apartment_context
    first_pose = Pose2D.from_xy_yaw(x=1.0, y=0.5, yaw=0.3, reference_frame=world.root)
    second_pose = Pose2D.from_xy_yaw(x=1.5, y=0.0, yaw=0.0, reference_frame=world.root)
    action = NavigatesToTwoPoses(first_pose=first_pose, second_pose=second_pose)
    executor = PumasPlanExecutor(
        context=StatechartContext.with_extensions(world=world, extensions=extensions)
    )

    executor.prepare(statechart_of(executor, action))

    assert [type(step) for step in action.nodes] == [
        PumasNavigateAction,
        PumasNavigateAction,
    ]
    assert [step.planar_goal_pose for step in action.nodes] == [
        first_pose,
        second_pose,
    ]
    assert executor.statechart.get_nodes_by_type(node_type=NavigateAction) == []


def test_a_path_planned_drive_is_driven_by_pumas_to_its_target(
    hsr_apartment_context,
):
    """
    The Pumas executor puts one Pumas action to the target of a path-planned drive in
    its place, so the drive plans no path of its own.
    """
    world, robot, extensions = hsr_apartment_context
    planar_goal_pose = Pose2D.from_xy_yaw(
        x=1.0, y=0.5, yaw=0.3, reference_frame=world.root
    )
    plan = Sequence(
        nodes=[
            PathPlanningNavigateAction(
                planar_goal_pose=planar_goal_pose, threshold=0.02
            )
        ]
    )
    executor = PumasPlanExecutor(
        context=StatechartContext.with_extensions(world=world, extensions=extensions)
    )

    executor.prepare(statechart_of(executor, plan))

    [pumas_navigation] = plan.nodes
    assert isinstance(pumas_navigation, PumasNavigateAction)
    assert pumas_navigation.planar_goal_pose is planar_goal_pose
    assert pumas_navigation.threshold == 0.02
    assert (
        executor.statechart.get_nodes_by_type(node_type=PathPlanningNavigateAction)
        == []
    )


def test_the_camera_keeps_looking_while_pumas_drives(hsr_apartment_context):
    """
    In a drive that looks at a target meanwhile, Pumas drives in the place of the path-
    planned drive, and the look stays beside it.
    """
    world, robot, extensions = hsr_apartment_context
    planar_goal_pose = Pose2D.from_xy_yaw(
        x=1.0, y=0.5, yaw=0.3, reference_frame=world.root
    )
    look = LookAtWhileDrivingAction(
        look_target=Pose.from_xyz_rpy(x=2.0, z=1.0, reference_frame=world.root)
    )
    action = NavigateAndLookAtAction(
        navigate=PathPlanningNavigateAction(planar_goal_pose=planar_goal_pose),
        look_at=look,
    )
    executor = PumasPlanExecutor(
        context=StatechartContext.with_extensions(world=world, extensions=extensions)
    )

    executor.prepare(statechart_of(executor, action))

    assert [type(step) for step in action.nodes] == [
        PumasNavigateAction,
        LookAtWhileDrivingAction,
    ]
    assert action.nodes[1] is look


def test_the_pumas_executor_rewrites_its_plans_with_pumas(hsr_apartment_context):
    """
    The Pumas executor rewrites its plans with the Pumas transformation.
    """
    world, robot, extensions = hsr_apartment_context

    executor = PumasPlanExecutor(
        context=StatechartContext.with_extensions(world=world, extensions=extensions)
    )

    assert any(
        isinstance(transformation, NavigateWithPumas)
        for transformation in executor.plan_adaptations
    )
    assert any(
        isinstance(transformation, PlanPathsWithPumas)
        for transformation in executor.plan_adaptations
    )
