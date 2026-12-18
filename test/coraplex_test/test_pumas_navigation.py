"""
Tests of driving the base with the Pumas navigation of the lab: the statechart node
talking to Pumas, the action creating it and the plan transformation putting it in the
place of a navigation.
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass
from datetime import timedelta

import pytest
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty

from coraplex.exceptions import NavigationGoalNotHeard, NavigationTimedOut
from coraplex.pumas_navigation import (
    NavigateWithPumas,
    PlanPathsWithPumas,
    PumasNavigateAction,
    PumasNavigation,
    PumasPlanExecutor,
    PumasTopic,
)
from coraplex.robot_plans.actions.base import SequentialAction
from coraplex.robot_plans.actions.composite.facing import NavigateAndLookAtAction
from coraplex.robot_plans.actions.core.navigation import (
    LookAtWhileDrivingAction,
    NavigateAction,
    PathPlanningNavigateAction,
)
from cramph.composites import Sequence
from cramph.context import StatechartContext
from cramph.data_types import LifeCycleValue
from cramph.executor import StatechartExecutor
from cramph.node import EndStatechart, StatechartNode
from cramph.statechart import Statechart
from giskardpy.motion_control import MotionControl
from giskardpy.motion_statechart.context import ExternalDriveControl
from giskardpy.motion_statechart.tasks.cartesian_tasks import CartesianOrientation

from giskardpy.motion_statechart.ros_context import RosNodeAccess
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


def wait_until_pumas_listens(navigation: PumasNavigation) -> None:
    """
    Wait, in real time, until a subscriber of :attr:`PumasTopic.GOAL` was discovered.
    """
    deadline = time.monotonic() + 5.0
    while navigation.goal_publisher.get_subscription_count() == 0:
        assert time.monotonic() < deadline
        time.sleep(0.01)


def received_goals(ros_node) -> list[PoseStamped]:
    """
    :return: The list every goal that reaches :attr:`PumasTopic.GOAL` is appended to.
    """
    goals = []
    ros_node.create_subscription(PoseStamped, PumasTopic.GOAL, goals.append, 1)
    return goals


def received_stops(ros_node) -> list[Empty]:
    """
    :return: The list every message that reaches :attr:`PumasTopic.STOP` is appended to.
    """
    stops = []
    ros_node.create_subscription(Empty, PumasTopic.STOP, stops.append, 10)
    return stops


def wait_for_messages(messages: list, *, count: int) -> None:
    """
    Wait, in real time, until `messages` holds `count` messages, or at most 5 seconds.
    """
    deadline = time.monotonic() + 5.0
    while len(messages) < count and time.monotonic() < deadline:
        time.sleep(0.01)


def place_base_at(world: World, pose: Pose) -> None:
    """
    Put the base of `world` at `pose`, as tf reports it on the real robot.
    """
    drive = drive_of(world)
    world.state[drive.x.id].position = float(pose.x)
    world.state[drive.y.id].position = float(pose.y)
    world.state[drive.yaw.id].position = float(pose.yaw)
    world.notify_state_change()


# %% talking to Pumas


def test_pumas_is_sent_the_goal_in_the_map_frame(rclpy_node):
    """
    Pumas receives the goal once, in the frame of the root of the world.
    """
    world = build_map_with_base()
    goal_position = goal_position_in(world)
    goals = received_goals(rclpy_node)
    navigation = PumasNavigation(goal_position=goal_position, drive=drive_of(world))
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    wait_until_pumas_listens(navigation)

    executor.tick()
    deadline = time.monotonic() + 5.0
    while not goals and time.monotonic() < deadline:
        time.sleep(0.01)

    [sent] = goals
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
    goals = received_goals(rclpy_node)
    navigation = PumasNavigation(goal_position=goal_position, drive=drive_of(world))
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    wait_until_pumas_listens(navigation)

    executor.tick()
    wait_for_messages(goals, count=1)

    [sent] = goals
    orientation = sent.pose.orientation
    sent_yaw = 2 * math.atan2(orientation.z, orientation.w)
    assert sent_yaw == pytest.approx(
        math.atan2(float(goal_position.y), float(goal_position.x))
    )


def test_pumas_is_not_sent_the_goal_when_the_base_already_stands_there(rclpy_node):
    """
    A base already standing at the goal position sends Pumas no goal, which could reach
    Pumas only after the stop the navigation sends as it ends.
    """
    world = build_map_with_base()
    goal_position = goal_position_in(world)
    place_base_at(
        world,
        Pose.from_xyz_rpy(
            x=goal_position.x, y=goal_position.y, reference_frame=world.root
        ),
    )
    goals = received_goals(rclpy_node)
    navigation = PumasNavigation(goal_position=goal_position, drive=drive_of(world))
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    wait_until_pumas_listens(navigation)

    executor.tick_until_end(timeout=10)
    wait_for_messages(goals, count=1)

    assert navigation.life_cycle_state == LifeCycleValue.SUCCEEDED
    assert goals == []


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


def test_the_drive_is_given_back_once_the_base_stands_at_the_goal(rclpy_node):
    """
    Arriving at the goal ends the navigation and gives the drive back to Giskard.
    """
    world = build_map_with_base()
    goal_position = goal_position_in(world)
    received_goals(rclpy_node)
    navigation = PumasNavigation(goal_position=goal_position, drive=drive_of(world))
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    wait_until_pumas_listens(navigation)
    executor.tick()

    place_base_at(
        world,
        Pose.from_xyz_rpy(
            x=goal_position.x, y=goal_position.y, reference_frame=world.root
        ),
    )
    executor.tick_until_end(timeout=10)

    assert navigation.life_cycle_state == LifeCycleValue.SUCCEEDED
    assert released_drives(executor) == set()


def test_the_navigation_succeeds_at_the_goal_position_in_any_orientation(rclpy_node):
    """
    Arriving is judged by the position alone, so Pumas is never kept driving to turn the
    base.
    """
    world = build_map_with_base()
    goal_position = goal_position_in(world)
    received_goals(rclpy_node)
    navigation = PumasNavigation(goal_position=goal_position, drive=drive_of(world))
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    wait_until_pumas_listens(navigation)
    executor.tick()

    place_base_at(
        world,
        Pose.from_xyz_rpy(
            x=goal_position.x,
            y=goal_position.y,
            yaw=math.pi,
            reference_frame=world.root,
        ),
    )
    executor.tick_until_end(timeout=10)

    assert navigation.life_cycle_state == LifeCycleValue.SUCCEEDED


def test_pumas_is_stopped_once_the_base_stands_at_the_goal(rclpy_node):
    """
    Arriving at the goal stops Pumas once, so it does not drive on while Giskard has the
    drive back.
    """
    world = build_map_with_base()
    goal_position = goal_position_in(world)
    received_goals(rclpy_node)
    stops = received_stops(rclpy_node)
    navigation = PumasNavigation(goal_position=goal_position, drive=drive_of(world))
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    wait_until_pumas_listens(navigation)
    executor.tick()

    place_base_at(
        world,
        Pose.from_xyz_rpy(
            x=goal_position.x, y=goal_position.y, reference_frame=world.root
        ),
    )
    executor.tick_until_end(timeout=10)
    wait_for_messages(stops, count=2)

    assert len(stops) == 1


def test_pumas_is_stopped_when_the_statechart_is_cleaned_up_before_arriving(
    rclpy_node,
):
    """
    A statechart cleaned up while the base is still on its way, as when its goal is
    canceled, stops Pumas.
    """
    world = build_map_with_base()
    received_goals(rclpy_node)
    stops = received_stops(rclpy_node)
    navigation = PumasNavigation(
        goal_position=goal_position_in(world), drive=drive_of(world)
    )
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    wait_until_pumas_listens(navigation)
    executor.tick()

    executor.statechart.cleanup_nodes()
    wait_for_messages(stops, count=1)

    assert len(stops) == 1


def test_pumas_is_not_stopped_when_it_was_never_sent_the_goal(rclpy_node):
    """
    A navigation cleaned up before Pumas listened leaves Pumas alone.
    """
    world = build_map_with_base()
    stops = received_stops(rclpy_node)
    navigation = PumasNavigation(
        goal_position=goal_position_in(world), drive=drive_of(world)
    )
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    executor.tick()

    executor.statechart.cleanup_nodes()
    wait_for_messages(stops, count=1)

    assert stops == []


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

    with pytest.raises(NavigationGoalNotHeard):
        executor.tick_until_end(timeout=10)


def test_the_navigation_raises_when_the_base_does_not_arrive(rclpy_node):
    """
    A base that does not arrive makes the navigation raise once its timeout passed.
    """
    world = build_map_with_base()
    received_goals(rclpy_node)
    navigation = PumasNavigation(
        goal_position=goal_position_in(world),
        drive=drive_of(world),
        timeout=timedelta(seconds=1),
    )
    executor = compile_navigation(
        ros_node=rclpy_node, world=world, navigation=navigation
    )
    wait_until_pumas_listens(navigation)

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


# %% the action


def test_the_action_has_pumas_drive_to_the_position_before_the_base_turns(
    hsr_apartment_context,
):
    """
    The action first has Pumas drive the robot's drive to the position of its pose, and
    only then turns the base on the spot to the orientation of its pose.
    """
    world, robot, extensions = hsr_apartment_context
    planar_goal_pose = Pose2D.from_xy_yaw(
        x=1.0, y=0.5, yaw=0.3, reference_frame=world.root
    )
    action = PumasNavigateAction(planar_goal_pose=planar_goal_pose)
    executor = PumasPlanExecutor(
        context=StatechartContext.with_extensions(world=world, extensions=extensions)
    )

    executor.prepare(statechart_of(executor, action))

    navigation, turn = action.nodes
    expected_goal = robot.mobile_base.pose_facing(heading=planar_goal_pose)
    assert isinstance(navigation, PumasNavigation)
    assert navigation.drive is robot.drive
    assert [
        float(navigation.goal_position.x),
        float(navigation.goal_position.y),
    ] == pytest.approx([float(expected_goal.x), float(expected_goal.y)])
    assert isinstance(turn, CartesianOrientation)
    assert turn.kinematic_chain.tip is robot.drive.child
    assert turn.goal_orientation.to_np() == pytest.approx(
        expected_goal.rotation_matrix.to_np()
    )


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

    _, turn = action.nodes
    expected_goal = robot.mobile_base.pose_facing(heading=planar_goal_pose)
    end = robot.drive.child.global_pose
    assert [float(end.x), float(end.y)] == pytest.approx(
        [float(start.x), float(start.y)], abs=1e-3
    )
    assert float(end.yaw) == pytest.approx(float(expected_goal.yaw), abs=turn.threshold)


# %% the plan transformation


def test_a_navigation_of_a_plan_is_driven_by_pumas(hsr_apartment_context):
    """
    The Pumas executor puts a Pumas action in the place of a navigation.
    """
    world, robot, extensions = hsr_apartment_context
    planar_goal_pose = Pose2D.from_xy_yaw(
        x=1.0, y=0.5, yaw=0.3, reference_frame=world.root
    )
    plan = Sequence(nodes=[NavigateAction(planar_goal_pose=planar_goal_pose)])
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
        nodes=[PathPlanningNavigateAction(planar_goal_pose=planar_goal_pose)]
    )
    executor = PumasPlanExecutor(
        context=StatechartContext.with_extensions(world=world, extensions=extensions)
    )

    executor.prepare(statechart_of(executor, plan))

    [pumas_navigation] = plan.nodes
    assert isinstance(pumas_navigation, PumasNavigateAction)
    assert pumas_navigation.planar_goal_pose is planar_goal_pose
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
