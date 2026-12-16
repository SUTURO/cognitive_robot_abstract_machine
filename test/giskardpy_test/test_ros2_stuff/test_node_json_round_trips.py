"""
Every motion statechart node class that talks to ROS sent through JSON inside a
statechart.
"""

from __future__ import annotations

from enum import StrEnum
from functools import partial
from importlib.util import find_spec

import pytest
from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from geometry_msgs.msg import WrenchStamped
from griplink_interfaces.action import Flexgrip, Grip
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer
from rclpy.action.server import ServerGoalHandle
from rclpy.node import Node
from rclpy.service import Service
from rosidl_runtime_py.utilities import get_action
from std_srvs.srv import Trigger
from typing_extensions import Any, Iterator

from cramph.context import StatechartContext
from cramph.executor import StatechartExecutor
from cramph.node import StatechartNode
from giskardpy.motion_control import MotionControl
from giskardpy.motion_statechart import ros2_nodes
from giskardpy.motion_statechart.ros2_nodes.force_torque_monitor import (
    AverageForceLimit,
    ForceImpactMonitor,
    ForceTorqueNode,
)
from giskardpy.motion_statechart.ros2_nodes.force_torque_tare import (
    RetareForceTorqueSensor,
)
from giskardpy.motion_statechart.ros2_nodes.griplink import (
    GriplinkFlexActionServerTask,
    GriplinkPresetActionServerTask,
)
from giskardpy.motion_statechart.ros2_nodes.action_servers import (
    NavigateActionServerTask,
)
from giskardpy.motion_statechart.ros2_nodes.hsr_gripper import (
    HSRBGripperTrajectoryTask,
)
from giskardpy.motion_statechart.ros2_nodes.hsrb_hand import (
    HSRBHandActionServerTask,
    HSRBHandEffort,
    HSRBHandInterface,
)
from giskardpy.motion_statechart.ros2_nodes.robotiq import (
    RobotiqGripperActionServerTask,
)
from giskardpy.motion_statechart.ros2_nodes.topics import (
    PublishOnStart,
    TopicNode,
    TopicPublisherNode,
    TopicSubscriberNode,
    WaitForMessage,
)
from giskardpy.motion_statechart.ros_context import RosNodeAccess
from krrood_spatial_math.spatial_types import Pose

from ..motion_control_context import create_context_with_motion_control
from ...statechart_json_round_trip import (
    NodeRoundTripCase,
    NodeRoundTripTests,
    concrete_node_types,
)

# %% nodes of the cases


class RosName(StrEnum):
    """
    The names the nodes of the cases talk to ROS under.
    """

    WRENCH_TOPIC = "wrench"
    RETARE_SERVICE = "retare"
    NAVIGATION_ACTION = "navigate"
    GRIP_ACTION = "grip"
    FLEXGRIP_ACTION = "flexgrip"
    ROBOTIQ_GRIPPER_ACTION = "robotiq_gripper"
    HSRB_GRIPPER_TRAJECTORY_ACTION = "hsrb_gripper_trajectory"
    HSRB_HAND_GRASP_ACTION = "hsrb_hand_grasp"


def _cases() -> list[NodeRoundTripCase]:
    """
    :return: One case per motion statechart node class that talks to ROS and can be
        built here.
    """
    cases = [
        NodeRoundTripCase(
            ForceTorqueNode,
            lambda world: [ForceTorqueNode(topic_name=RosName.WRENCH_TOPIC)],
        ),
        NodeRoundTripCase(
            ForceImpactMonitor,
            lambda world: [
                ForceImpactMonitor(topic_name=RosName.WRENCH_TOPIC, force_threshold=10)
            ],
        ),
        NodeRoundTripCase(
            AverageForceLimit,
            lambda world: [
                AverageForceLimit(topic_name=RosName.WRENCH_TOPIC, force_limit=2.5)
            ],
        ),
        NodeRoundTripCase(
            RetareForceTorqueSensor,
            lambda world: [
                RetareForceTorqueSensor(retare_service=RosName.RETARE_SERVICE)
            ],
        ),
        NodeRoundTripCase(
            WaitForMessage,
            lambda world: [
                WaitForMessage(topic_name=RosName.WRENCH_TOPIC, msg_type=WrenchStamped)
            ],
        ),
        NodeRoundTripCase(
            PublishOnStart,
            lambda world: [
                PublishOnStart(topic_name=RosName.WRENCH_TOPIC, msg=WrenchStamped())
            ],
        ),
        NodeRoundTripCase(
            NavigateActionServerTask,
            lambda world: [
                NavigateActionServerTask(
                    action_topic=RosName.NAVIGATION_ACTION,
                    message_type=NavigateToPose,
                    target_pose=Pose.from_xyz_rpy(x=0.1, reference_frame=world.root),
                    base_link=world.get_kinematic_structure_entity_by_name("tip"),
                )
            ],
        ),
        NodeRoundTripCase(
            GriplinkPresetActionServerTask,
            lambda world: [
                GriplinkPresetActionServerTask(
                    action_topic=RosName.GRIP_ACTION, message_type=Grip
                )
            ],
        ),
        NodeRoundTripCase(
            GriplinkFlexActionServerTask,
            lambda world: [
                GriplinkFlexActionServerTask(
                    action_topic=RosName.FLEXGRIP_ACTION,
                    message_type=Flexgrip,
                    grip_position=0.05,
                )
            ],
        ),
        NodeRoundTripCase(
            RobotiqGripperActionServerTask,
            lambda world: [
                RobotiqGripperActionServerTask(
                    action_topic=RosName.ROBOTIQ_GRIPPER_ACTION, target_position=0.03
                )
            ],
        ),
        NodeRoundTripCase(
            HSRBGripperTrajectoryTask,
            lambda world: [
                HSRBGripperTrajectoryTask(
                    action_topic=RosName.HSRB_GRIPPER_TRAJECTORY_ACTION,
                    target_position=0.5,
                )
            ],
        ),
    ]
    if _hsrb_hand_interface_is_installed():
        cases.append(
            NodeRoundTripCase(
                HSRBHandActionServerTask,
                lambda world: [
                    HSRBHandActionServerTask(
                        action_topic=RosName.HSRB_HAND_GRASP_ACTION,
                        effort=HSRBHandEffort.CLOSE,
                    )
                ],
            )
        )
    return cases


def _node_types_never_added_to_a_statechart() -> set[type[StatechartNode]]:
    """
    :return: The node classes that only hold what their subclasses share.
    """
    return {TopicNode, TopicSubscriberNode, TopicPublisherNode}


def _hsrb_hand_interface_is_installed() -> bool:
    """
    :return: Whether the package of the HSRB hand's grasp action is installed, which only
        installations for the real HSRB have.
    """
    package, _, _ = HSRBHandInterface.GRASP_ACTION_TYPE.partition("/")
    return find_spec(package) is not None


def _node_types_whose_interface_is_missing() -> set[type[StatechartNode]]:
    """
    :return: The node classes that cannot be built here, since their ROS interface is
        not installed.
    """
    if _hsrb_hand_interface_is_installed():
        return set()
    return {HSRBHandActionServerTask}


# %% sender and receiver


@pytest.fixture(params=_cases(), ids=lambda case: case.node_type.__name__)
def case(request: pytest.FixtureRequest) -> NodeRoundTripCase:
    return request.param


def _reach_the_goal_at_once(goal: ServerGoalHandle) -> NavigateToPose.Result:
    goal.succeed()
    return NavigateToPose.Result()


@pytest.fixture(autouse=True)
def navigation_action_server(rclpy_node: Node) -> Iterator[ActionServer]:
    """
    :return: The action server the navigation task waits for before it is built.
    """
    server = ActionServer(
        rclpy_node,
        NavigateToPose,
        RosName.NAVIGATION_ACTION,
        _reach_the_goal_at_once,
    )
    yield server
    server.destroy()


@pytest.fixture(autouse=True)
def gripper_action_servers(rclpy_node: Node) -> Iterator[list[ActionServer]]:
    """
    :return: The action servers the gripper tasks wait for before they are built.
    """
    actions = [
        (Grip, RosName.GRIP_ACTION),
        (Flexgrip, RosName.FLEXGRIP_ACTION),
        (ParallelGripperCommand, RosName.ROBOTIQ_GRIPPER_ACTION),
        (FollowJointTrajectory, RosName.HSRB_GRIPPER_TRAJECTORY_ACTION),
    ]
    if _hsrb_hand_interface_is_installed():
        actions.append(
            (
                get_action(HSRBHandInterface.GRASP_ACTION_TYPE),
                RosName.HSRB_HAND_GRASP_ACTION,
            )
        )
    servers = [
        ActionServer(
            rclpy_node, action, name, partial(_finish_the_goal_at_once, action)
        )
        for action, name in actions
    ]
    yield servers
    for server in servers:
        server.destroy()


@pytest.fixture(autouse=True)
def retare_service(rclpy_node: Node) -> Iterator[Service]:
    """
    :return: The re-tare service the re-tare node waits for before it is set up.
    """
    service = rclpy_node.create_service(
        Trigger, RosName.RETARE_SERVICE, _retare_at_once
    )
    yield service
    rclpy_node.destroy_service(service)


def _retare_at_once(_: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
    """
    :return: A retare answered as applied at once.
    """
    response.success = True
    return response


def _finish_the_goal_at_once(action: type, goal: ServerGoalHandle) -> Any:
    """
    :return: The result of `action` that ends `goal` successfully.
    """
    goal.succeed()
    return action.Result()


@pytest.fixture()
def cases() -> list[NodeRoundTripCase]:
    return _cases()


@pytest.fixture()
def node_types_needing_a_case() -> set[type[StatechartNode]]:
    return (
        concrete_node_types(ros2_nodes)
        - _node_types_never_added_to_a_statechart()
        - _node_types_whose_interface_is_missing()
    )


@pytest.fixture()
def sending_context(
    case: NodeRoundTripCase, request: pytest.FixtureRequest, rclpy_node: Node
) -> StatechartContext:
    context = create_context_with_motion_control(
        request.getfixturevalue(case.world_fixture)
    )
    RosNodeAccess(ros_node=rclpy_node).extend_context(context=context)
    return context


@pytest.fixture()
def receiving_executor(
    case: NodeRoundTripCase, request: pytest.FixtureRequest, rclpy_node: Node
) -> StatechartExecutor:
    return StatechartExecutor(
        context=StatechartContext(world=request.getfixturevalue(case.world_fixture)),
        extensions=[RosNodeAccess(ros_node=rclpy_node), MotionControl()],
    )


# %% round trips


class TestRosNodeRoundTrips(NodeRoundTripTests):
    pass
