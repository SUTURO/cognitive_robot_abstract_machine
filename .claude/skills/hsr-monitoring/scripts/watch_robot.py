#!/usr/bin/env python3
"""
Listen to a running robot and report what is out of the ordinary::

    watch_robot.py FOLDER [--learn]

It touches no topic, service, action or parameter of the robot, and receives no pictures,
since they would load the network. ``--learn`` takes the first minute as the normal state
for later runs; use it only while the robot works properly.
"""

from __future__ import annotations

import argparse
import csv
import logging
import math
import re
import signal
import statistics
import sys
import time
from collections import Counter, defaultdict, deque
from dataclasses import dataclass, field
from datetime import datetime
from enum import StrEnum
from pathlib import Path
from types import FrameType
from xml.etree import ElementTree

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from control_msgs.msg import JointTrajectoryControllerState
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import WrenchStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import BatteryState, CameraInfo, Imu, JointState, LaserScan
from std_msgs.msg import Header, String
from tf2_msgs.msg import TFMessage
from typing_extensions import Any, Callable

from normal_state import JointRange, NormalState
from problems import ProblemLog, Severity

logger = logging.getLogger(__name__)

# %% names


class OutputFile(StrEnum):
    """
    The files written to the folder of a watch.
    """

    EVENTS = "events.jsonl"
    """
    Every beginning and end of a problem.
    """

    SUMMARY = "summary.md"
    """
    The state and the statistics since the start.
    """

    HISTORY = "history.csv"
    """
    One row of statistics per summary.
    """


class TopicEnding(StrEnum):
    """
    The endings of the topics that keep their last message for late listeners.
    """

    ROBOT_DESCRIPTION = "robot_description"
    """
    The URDF of the robot.
    """

    GOAL_STATUS = "/_action/status"
    """
    The state of the goals of an action server.
    """

    STATIC_TRANSFORMS = "/tf_static"
    """
    The transforms that stay.
    """


# %% streams


@dataclass(kw_only=True)
class Stream:
    """
    The arrivals of the messages of one topic.
    """

    is_steady: bool
    """
    Whether its messages come regularly, so that silence means something.
    """

    arrivals: deque[float] = field(default_factory=lambda: deque(maxlen=2000))
    """
    When the latest messages came, on the monotonic clock.
    """

    ages: deque[float] = field(default_factory=lambda: deque(maxlen=50))
    """
    How old the latest messages were when they came, in seconds.
    """

    count: int = 0
    """
    How many messages have come.
    """

    began: float = math.inf
    """
    When the first message came, on the monotonic clock.
    """

    def add_arrival(self) -> None:
        """
        Note that a message has come.
        """
        now = time.monotonic()
        self.arrivals.append(now)
        self.count += 1
        self.began = min(self.began, now)

    def add_age(self, *, header: Header) -> None:
        """
        :param header: The header of the message that has come.
        """
        if header.stamp.sec:
            sent = header.stamp.sec + header.stamp.nanosec * 1e-9
            self.ages.append(time.time() - sent)

    @property
    def silence(self) -> float:
        """
        How long no message has come, in seconds.
        """
        return time.monotonic() - self.arrivals[-1] if self.arrivals else math.inf

    @property
    def age(self) -> float | None:
        """
        How old its messages usually are at the moment; none if they do not tell.
        """
        return statistics.median(self.ages) if self.ages else None

    def compute_rate(self, *, window: float = 5.0) -> float:
        """
        :param window: The time in seconds to look back.
        :return: The messages per second.
        """
        now = time.monotonic()
        begin = max(now - window, self.began)
        recent = sum(arrival > begin for arrival in self.arrivals)
        return recent / max(now - begin, 1.0)


# %% limits


@dataclass(kw_only=True)
class AlertLimits:
    """
    From where on something is out of the ordinary.
    """

    localization_jump: float = 0.10
    """
    The correction of the localization at once, in metres or radians.
    """

    tracking_error: float = 0.10
    """
    The distance of a joint from its target, in radians or metres.
    """

    tracking_duration: float = 1.0
    """
    How long a joint has to be off its target, in seconds.
    """

    force_change: float = 30.0
    """
    The change of the force at the wrist within :attr:`force_window`, in newtons.
    """

    force_window: float = 0.2
    """
    The time the force is compared over, in seconds.
    """

    battery_charge: float = 0.25
    """
    The share of the charge that is low.
    """

    message_delay: float = 0.5
    """
    How much older than usual messages may be, in seconds.
    """

    joint_excess: float = 0.02
    """
    How far a joint may lie outside its limits, in radians or metres.
    """

    connection_silence: float = 5.0
    """
    How long nothing may come from the robot, in seconds.
    """

    rate_share: float = 0.5
    """
    The share of its usual rate a topic has to reach.
    """


# %% statistics


@dataclass(kw_only=True)
class ActionStatistics:
    """
    How the goals of one action server ended.
    """

    outcomes: Counter[int] = field(default_factory=Counter)
    """
    How often each final status of :class:`GoalStatus` came.
    """

    durations: list[float] = field(default_factory=list)
    """
    How long each goal took, in seconds.
    """


@dataclass(kw_only=True)
class ActivityTimes:
    """
    How the robot spent the watched time, in seconds.
    """

    watched: float = 0.0
    """
    The time with data from the robot.
    """

    moving: float = 0.0
    """
    The time in which a joint moved.
    """

    idle: float = 0.0
    """
    The time in which nothing moved and no goal was open.
    """

    def compute_share(self, *, seconds: float) -> float:
        """
        :return: The share of the watched time.
        """
        return seconds / self.watched if self.watched else 0.0


# %% the listener


@dataclass(kw_only=True, eq=False)
class RobotWatcher:
    """
    Listens to a robot, and compares what comes with what is usual.
    """

    node: Node
    """
    The node to listen with.
    """

    folder: Path
    """
    The folder to write to.
    """

    normal_state_file: Path
    """
    Where the normal state is kept.
    """

    is_learning: bool = False
    """
    Whether the data that comes is still taken as normal.
    """

    learning_time: float = 60.0
    """
    How long it is, in seconds.
    """

    limits: AlertLimits = field(default_factory=AlertLimits)
    """
    From where on something is out of the ordinary.
    """

    printed_severity: Severity = Severity.WARNING
    """
    The severity from which problems are printed.
    """

    starting_time: float = 15.0
    """
    How long after the start topics may still be missing or slow, in seconds.
    """

    check_period: float = 0.5
    """
    The time between two checks, in seconds.
    """

    problems: ProblemLog = field(init=False)
    """
    The problems so far.
    """

    normal_state: NormalState = field(init=False)
    """
    What is usual.
    """

    streams: dict[str, Stream] = field(default_factory=dict, init=False)
    """
    The arrivals on each topic that is listened to.
    """

    subscribed_types: set[type] = field(default_factory=set, init=False)
    """
    The types of the messages that are listened to.
    """

    began: float = field(default_factory=time.monotonic, init=False)
    """
    When the watch began, on the monotonic clock.
    """

    last_check: float = field(default_factory=time.monotonic, init=False)
    """
    When the last check was, on the monotonic clock.
    """

    last_silence: float = field(default=-math.inf, init=False)
    """
    When a topic was last silent, on the monotonic clock.
    """

    last_motion: float = field(default=-math.inf, init=False)
    """
    When a joint last moved, on the monotonic clock.
    """

    is_connection_lost: bool = field(default=False, init=False)
    """
    Whether nothing comes from the robot any more.
    """

    joint_limits: dict[str, JointRange] = field(default_factory=dict, init=False)
    """
    The limits of the joints in the robot's description.
    """

    joint_positions: dict[str, float] = field(default_factory=dict, init=False)
    """
    Where each joint was when it last moved.
    """

    seen_joint_ranges: dict[str, JointRange] = field(default_factory=dict, init=False)
    """
    The positions each joint has taken since the start.
    """

    localization: tuple[float, float, float] | None = field(default=None, init=False)
    """
    x, y and yaw of the odometry frame in the map.
    """

    forces: dict[str, deque[tuple[float, tuple[float, float, float]]]] = field(
        default_factory=lambda: defaultdict(lambda: deque(maxlen=500)), init=False
    )
    """
    When the latest forces of each sensor came, and the forces.
    """

    battery_charges: dict[str, float] = field(default_factory=dict, init=False)
    """
    The share of the charge each battery has left.
    """

    off_target_since: dict[str, float] = field(default_factory=dict, init=False)
    """
    Since when each joint is off its target, on the monotonic clock.
    """

    open_goals: dict[bytes, float] = field(default_factory=dict, init=False)
    """
    When each goal that is still open was first seen, on the monotonic clock.
    """

    actions: dict[str, ActionStatistics] = field(
        default_factory=lambda: defaultdict(ActionStatistics), init=False
    )
    """
    How the goals of each action server ended.
    """

    activity: ActivityTimes = field(default_factory=ActivityTimes, init=False)
    """
    How the robot spent the time.
    """

    present_nodes: dict[str, float] = field(default_factory=dict, init=False)
    """
    When each node was first seen, on the monotonic clock.
    """

    absent_nodes: dict[str, float] = field(default_factory=dict, init=False)
    """
    Since when a node that was there is not seen, on the monotonic clock.
    """

    def __post_init__(self) -> None:
        """
        Prepare the folder, and begin to look for topics.
        """
        self.folder.mkdir(parents=True, exist_ok=True)
        self.problems = ProblemLog(
            file=self.folder / OutputFile.EVENTS, printed_severity=self.printed_severity
        )
        self.normal_state = (
            NormalState()
            if self.is_learning
            else NormalState.from_file(file=self.normal_state_file)
        )
        self.node.create_timer(3.0, self.discover)
        self.node.create_timer(self.check_period, self.check)
        self.node.create_timer(10.0, self.write_summary)

    # %% finding what there is

    @property
    def steady_message_handlers(self) -> dict[type, Callable[..., None]]:
        """
        What is done with the messages that come regularly, by their type.
        """
        return {
            JointState: self.receive_joint_state,
            TFMessage: self.receive_transforms,
            WrenchStamped: self.receive_force,
            JointTrajectoryControllerState: self.receive_controller_state,
            CameraInfo: self.receive_header,
            Odometry: self.receive_header,
            LaserScan: self.receive_header,
            Imu: self.receive_header,
        }

    @property
    def occasional_message_handlers(self) -> dict[type, Callable[..., None]]:
        """
        What is done with the messages that come now and then, by their type.
        """
        return {
            Log: self.receive_log,
            DiagnosticArray: self.receive_diagnostics,
            BatteryState: self.receive_battery_state,
            GoalStatusArray: self.receive_goal_states,
            String: self.receive_robot_description,
        }

    def discover(self) -> None:
        """
        Listen to the topics that are new, and see which nodes have gone.
        """
        steady, occasional = (
            {self.name_message_type(message_type=t): t for t in handlers}
            for handlers in (
                self.steady_message_handlers,
                self.occasional_message_handlers,
            )
        )
        for topic, (type_name, *_) in self.node.get_topic_names_and_types():
            is_steady = type_name in steady
            if topic in self.streams or type_name not in steady | occasional:
                continue
            message_type = (steady | occasional)[type_name]
            is_description = topic.endswith(TopicEnding.ROBOT_DESCRIPTION)
            if message_type is String and not is_description:
                continue
            if self.node.count_publishers(topic):
                self.listen(topic=topic, message_type=message_type, is_steady=is_steady)
        self.check_nodes()

    @staticmethod
    def name_message_type(*, message_type: type) -> str:
        """
        :return: The name ROS gives the type, such as ``sensor_msgs/msg/JointState``.
        """
        package, kind, *_ = message_type.__module__.split(".")
        return f"{package}/{kind}/{message_type.__name__}"

    def listen(self, *, topic: str, message_type: type, is_steady: bool) -> None:
        """
        Subscribe to a topic.

        :param topic: The topic.
        :param message_type: The type of its messages.
        :param is_steady: Whether its messages come regularly.
        """
        handlers = self.steady_message_handlers | self.occasional_message_handlers
        handle = handlers[message_type]
        is_kept = topic.endswith(tuple(TopicEnding))
        stream = Stream(
            is_steady=is_steady and not topic.endswith(TopicEnding.STATIC_TRANSFORMS)
        )

        def receive(message: Any) -> None:
            """
            Note the arrival of a message, and hand it on with its topic.
            """
            stream.add_arrival()
            handle(topic=topic, message=message)

        self.streams[topic] = stream
        self.subscribed_types.add(message_type)
        self.node.create_subscription(
            message_type,
            topic,
            receive,
            QoSProfile(
                depth=50,
                reliability=ReliabilityPolicy.RELIABLE
                if is_kept
                else ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.TRANSIENT_LOCAL
                if is_kept
                else DurabilityPolicy.VOLATILE,
            ),
        )

    def check_nodes(
        self, *, patience: float = 8.0, shortest_presence: float = 15.0
    ) -> None:
        """
        Report the nodes that have gone.

        :param patience: How long a node may be away, in seconds.
        :param shortest_presence: How long, in seconds, a node must have been there for
            its end to matter, unlike that of a command line tool.
        """
        now = time.monotonic()
        present = {
            f"{namespace.rstrip('/')}/{name}"
            for name, namespace in self.node.get_node_names_and_namespaces()
            if name != self.node.get_name() and not name.startswith("_ros2cli")
        }
        for name in present:
            self.present_nodes.setdefault(name, now)
            self.absent_nodes.pop(name, None)
        for name in self.present_nodes.keys() - present:
            left = self.absent_nodes.setdefault(name, now)
            if now - left < patience:
                continue
            presence = left - self.present_nodes.pop(name)
            del self.absent_nodes[name]
            if presence > shortest_presence:
                severity = Severity.INFO if self.is_connection_lost else Severity.ERROR
                self.problems.report_moment(
                    key=f"node {name}", severity=severity, text=f"node {name} is gone"
                )

    # %% receiving

    def receive_header(self, *, topic: str, message: Any) -> None:
        """
        Note how old a message is of which only the header is of interest.
        """
        self.streams[topic].add_age(header=message.header)

    def receive_joint_state(self, *, topic: str, message: JointState) -> None:
        """
        Note which joints move, and report those beyond their limits.
        """
        self.receive_header(topic=topic, message=message)
        for joint, position in zip(message.name, message.position):
            last_position = self.joint_positions.setdefault(joint, position)
            if abs(position - last_position) > 0.005:
                self.last_motion = time.monotonic()
                self.joint_positions[joint] = position
            here = JointRange(lower=position, upper=position)
            seen = self.seen_joint_ranges.get(joint, here)
            self.seen_joint_ranges[joint] = seen.extend(other=here)
            if self.is_learning or joint not in self.joint_limits:
                continue
            allowed = self.joint_limits[joint]
            if joint in self.normal_state.joint_ranges:
                allowed = allowed.extend(other=self.normal_state.joint_ranges[joint])
            excess = allowed.distance_outside(position=position)
            if excess > self.limits.joint_excess:
                self.problems.report_ongoing(
                    key=f"limit {joint}",
                    severity=Severity.WARNING,
                    text=f"{joint} is {excess:.3f} beyond its limits and what is usual",
                )

    def receive_transforms(self, *, topic: str, message: TFMessage) -> None:
        """
        Report the jumps of the localization.
        """
        for stamped in message.transforms:
            frames = (stamped.header.frame_id, stamped.child_frame_id)
            if tuple(frame.strip("/") for frame in frames) != ("map", "odom"):
                continue
            position, rotation = (
                stamped.transform.translation,
                stamped.transform.rotation,
            )
            yaw = 2 * math.atan2(rotation.z, rotation.w)
            last = self.localization or (position.x, position.y, yaw)
            self.localization = (position.x, position.y, yaw)
            distance = math.dist(last[:2], self.localization[:2])
            turn = abs(math.remainder(yaw - last[2], 2 * math.pi))
            if max(distance, turn) > self.limits.localization_jump:
                self.problems.report_moment(
                    key="localization",
                    severity=Severity.WARNING,
                    text=f"the localization jumped by {100 * distance:.0f} cm and "
                    f"{math.degrees(turn):.0f} degrees",
                )

    def receive_force(self, *, topic: str, message: WrenchStamped) -> None:
        """
        Report sudden changes of the force.
        """
        self.receive_header(topic=topic, message=message)
        now = time.monotonic()
        force = message.wrench.force
        forces = self.forces[topic]
        forces.append((now, (force.x, force.y, force.z)))
        while now - forces[0][0] > self.limits.force_window:
            forces.popleft()
        change = math.dist(forces[0][1], forces[-1][1])
        if change > self.limits.force_change:
            self.problems.report_moment(
                key=f"force {topic}",
                severity=Severity.WARNING,
                text=f"the force on {topic} changed by {change:.0f} N within "
                f"{self.limits.force_window} s",
            )

    def receive_controller_state(
        self, *, topic: str, message: JointTrajectoryControllerState
    ) -> None:
        """
        Report the joints that stay off their targets.
        """
        self.receive_header(topic=topic, message=message)
        now = time.monotonic()
        for joint, error in zip(message.joint_names, message.error.positions):
            if abs(error) < self.limits.tracking_error:
                self.off_target_since.pop(joint, None)
                continue
            since = self.off_target_since.setdefault(joint, now)
            if now - since > self.limits.tracking_duration:
                self.problems.report_ongoing(
                    key=f"tracking {joint}",
                    severity=Severity.WARNING,
                    text=f"{joint} stays {abs(error):.2f} off its target",
                )

    def receive_log(self, *, topic: str, message: Log) -> None:
        """
        Report the warnings and errors nodes log, those that differ only in numbers as
        one.
        """
        if message.level < Severity.WARNING:
            return
        text = message.msg.strip()
        pattern = re.sub(r"0x[0-9a-f]+|\d+(\.\d+)?", "#", text.split("\n")[0])
        is_error = message.level >= Severity.ERROR
        self.problems.report_moment(
            key=f"log {message.name} {pattern[:160]}",
            severity=Severity.ERROR if is_error else Severity.INFO,
            text=f"{message.name} says: {text[:200]}",
        )

    def receive_diagnostics(self, *, topic: str, message: DiagnosticArray) -> None:
        """
        Report the parts whose diagnostics are not fine.
        """
        for status in message.status:
            if status.level == DiagnosticStatus.OK:
                continue
            is_warning = status.level == DiagnosticStatus.WARN
            self.problems.report_ongoing(
                key=f"diagnostics {status.name}",
                severity=Severity.WARNING if is_warning else Severity.ERROR,
                text=f"diagnostics of {status.name}: {status.message}",
            )

    def receive_battery_state(self, *, topic: str, message: BatteryState) -> None:
        """
        Report a low battery.
        """
        charge = message.percentage
        if math.isnan(charge):
            return
        # the message asks for a share, but some drivers send percent
        charge = charge / 100 if charge > 1 else charge
        self.battery_charges[topic] = charge
        if charge < self.limits.battery_charge:
            self.problems.report_ongoing(
                key=f"battery {topic}",
                severity=Severity.WARNING,
                text=f"the battery is at {100 * charge:.0f} %",
            )

    def receive_goal_states(self, *, topic: str, message: GoalStatusArray) -> None:
        """
        Note how goals end, and report those that were aborted or cancelled.
        """
        action = topic.removesuffix(TopicEnding.GOAL_STATUS)
        endings = {
            GoalStatus.STATUS_SUCCEEDED,
            GoalStatus.STATUS_CANCELED,
            GoalStatus.STATUS_ABORTED,
        }
        for entry in message.status_list:
            goal = bytes(entry.goal_info.goal_id.uuid)
            if entry.status not in endings:
                self.open_goals.setdefault(goal, time.monotonic())
                continue
            # one that ended before the watch began says nothing about it
            if goal not in self.open_goals:
                continue
            duration = time.monotonic() - self.open_goals.pop(goal)
            self.actions[action].outcomes[entry.status] += 1
            self.actions[action].durations.append(duration)
            if entry.status == GoalStatus.STATUS_SUCCEEDED:
                continue
            is_aborted = entry.status == GoalStatus.STATUS_ABORTED
            outcome = "aborted" if is_aborted else "cancelled"
            self.problems.report_moment(
                key=f"goal {action} {outcome}",
                severity=Severity.ERROR if is_aborted else Severity.INFO,
                text=f"a goal of {action} was {outcome} after {duration:.1f} s",
            )

    def receive_robot_description(self, *, topic: str, message: String) -> None:
        """
        Read the limits of the joints.
        """
        for joint in ElementTree.fromstring(message.data).iter("joint"):
            limit = joint.find("limit")
            if joint.get("type") in ("revolute", "prismatic") and limit is not None:
                self.joint_limits[joint.get("name")] = JointRange(
                    lower=float(limit.get("lower", 0)),
                    upper=float(limit.get("upper", 0)),
                )

    # %% checking

    @property
    def steady_streams(self) -> dict[str, Stream]:
        """
        The topics whose messages come regularly and have come at least once.
        """
        return {t: s for t, s in self.streams.items() if s.is_steady and s.count}

    def check(self) -> None:
        """
        Compare what has come with what is usual.
        """
        now = time.monotonic()
        elapsed, self.last_check = now - self.last_check, now
        if elapsed > 5 * self.check_period:
            # then the silence is that of this process, not of the robot
            self.problems.report_moment(
                key="monitor",
                severity=Severity.WARNING,
                text=f"the monitor itself was stuck for {elapsed:.1f} s",
            )
            for stream in self.steady_streams.values():
                stream.arrivals.append(now)
            return
        if self.is_learning and now - self.began > self.learning_time:
            self.finish_learning()
        self.check_connection()
        if not self.is_connection_lost and self.steady_streams and not self.is_learning:
            self.add_activity(elapsed=elapsed)
            self.check_missing_topics()
            self.check_silent_topics()
            self.check_slow_topics()
            self.check_ages()
        self.problems.close_unreported()

    def check_connection(self) -> None:
        """
        Report if nothing comes from the robot.
        """
        streams = self.steady_streams
        is_starting = time.monotonic() - self.began < self.starting_time
        if not streams and not is_starting:
            self.problems.report_ongoing(
                key="nothing",
                severity=Severity.ERROR,
                text="nothing received at all: robot off, other ROS_DOMAIN_ID or network",
            )
        self.is_connection_lost = len(streams) > 1 and all(
            stream.silence > self.limits.connection_silence
            for stream in streams.values()
        )
        if self.is_connection_lost:
            self.last_silence = time.monotonic()
            self.problems.report_ongoing(
                key="connection",
                severity=Severity.ERROR,
                text="no data from the robot any more: robot off, network, or end of a bag",
            )
            self.problems.keep_open()

    def add_activity(self, *, elapsed: float) -> None:
        """
        :param elapsed: The time since the last check, in seconds.
        """
        self.activity.watched += elapsed
        if time.monotonic() - self.last_motion < 1:
            self.activity.moving += elapsed
        elif not self.open_goals:
            self.activity.idle += elapsed

    def check_missing_topics(self) -> None:
        """
        Report the usual topics that have not come at all.
        """
        if time.monotonic() - self.began < self.starting_time:
            return
        for topic in self.normal_state.rates.keys() - self.steady_streams.keys():
            self.problems.report_ongoing(
                key=f"missing {topic}",
                severity=Severity.ERROR,
                text=f"{topic} is not there, although it usually is",
            )

    def check_silent_topics(self) -> None:
        """
        Report the topics that have stopped, several at once as one problem.
        """
        silent = {}
        for topic, stream in self.steady_streams.items():
            usual_rate = self.normal_state.rates.get(topic, 5.0)
            if stream.count > 5 and stream.silence > max(1.0, 10 / usual_rate):
                silent[topic] = stream.silence
        if not silent:
            return
        self.last_silence = time.monotonic()
        if len(silent) == 1:
            [(topic, silence)] = silent.items()
            self.problems.report_ongoing(
                key=f"silent {topic}",
                severity=Severity.ERROR,
                text=f"{topic} is silent for {silence:.0f} s",
            )
            return
        self.problems.report_ongoing(
            key="dropout",
            severity=Severity.ERROR,
            text=f"{len(silent)} topics are silent at once for {max(silent.values()):.0f} "
            "s, so rather network or computer than a sensor: "
            + ", ".join(sorted(silent)),
        )

    def check_slow_topics(self) -> None:
        """
        Report the topics that come much less often than usual.
        """
        now = time.monotonic()
        # right after a gap every rate is low, which is nothing new
        if now - self.began < self.starting_time or now - self.last_silence < 8:
            return
        for topic, stream in self.steady_streams.items():
            usual_rate = self.normal_state.rates.get(topic, 0.0)
            rate = stream.compute_rate()
            if rate < self.limits.rate_share * usual_rate and now - stream.began > 6:
                self.problems.report_ongoing(
                    key=f"slow {topic}",
                    severity=Severity.WARNING,
                    text=f"{topic} comes {rate:.0f} times per second instead of "
                    f"{usual_rate:.0f}",
                )

    def check_ages(self) -> None:
        """
        Report the topics whose messages are older than usual.
        """
        for topic, stream in self.steady_streams.items():
            if stream.age is None:
                continue
            if self.is_played_back(age=stream.age):
                self.problems.report_ongoing(
                    key="clock",
                    severity=Severity.INFO,
                    text="the time stamps are days old: a recording is being played",
                )
                continue
            usual_age = self.normal_state.ages.get(topic, 0.0)
            if abs(stream.age - usual_age) > self.limits.message_delay:
                self.problems.report_ongoing(
                    key=f"delay {topic}",
                    severity=Severity.WARNING,
                    text=f"messages of {topic} are {stream.age:.2f} s old, usually "
                    f"{usual_age:.2f}: network delay, or clocks that differ",
                )

    @staticmethod
    def is_played_back(*, age: float) -> bool:
        """
        :param age: How old messages are when they come, in seconds.
        :return: Whether they are so old that they must come from a recording.
        """
        return abs(age) > 86400

    def finish_learning(self) -> None:
        """
        Keep what has come so far as the normal state.
        """
        streams = self.steady_streams
        self.normal_state = NormalState(
            learned_at=datetime.now().isoformat(timespec="seconds"),
            rates={
                topic: round(stream.compute_rate(), 1)
                for topic, stream in streams.items()
                if stream.count > 20
            },
            ages={
                topic: stream.age
                for topic, stream in streams.items()
                if stream.age is not None and not self.is_played_back(age=stream.age)
            },
            joint_ranges=self.seen_joint_ranges,
        )
        self.normal_state.save(file=self.normal_state_file)
        self.is_learning = False
        logger.info(
            "learned the normal state of %s topics: %s",
            len(self.normal_state.rates),
            self.normal_state_file,
        )

    # %% summing up

    def write_summary(self) -> None:
        """
        Write the summary, and add a row to the history.
        """
        sections = [
            *self.summarize_state(),
            *self.summarize_problems(),
            *self.summarize_actions(),
            *self.summarize_topics(),
        ]
        (self.folder / OutputFile.SUMMARY).write_text("\n".join(sections) + "\n")
        history = self.folder / OutputFile.HISTORY
        activity = self.activity
        aborted = sum(
            action.outcomes[GoalStatus.STATUS_ABORTED]
            for action in self.actions.values()
        )
        row = {
            "time": datetime.now().isoformat(timespec="seconds"),
            "open_problems": len(self.problems.open_problems),
            "lowest_battery": min(self.battery_charges.values(), default=""),
            "moving_share": f"{activity.compute_share(seconds=activity.moving):.3f}",
            "idle_share": f"{activity.compute_share(seconds=activity.idle):.3f}",
            "ended_goals": sum(len(a.durations) for a in self.actions.values()),
            "aborted_goals": aborted,
        }
        is_new = not history.is_file()
        with history.open("a", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=list(row))
            if is_new:
                writer.writeheader()
            writer.writerow(row)

    def summarize_state(self) -> list[str]:
        """
        :return: The lines on the watch as a whole.
        """
        minutes = (time.monotonic() - self.began) / 60
        activity = self.activity
        moving = 100 * activity.compute_share(seconds=activity.moving)
        idle = 100 * activity.compute_share(seconds=activity.idle)
        charges = [f"{100 * charge:.0f} %" for charge in self.battery_charges.values()]
        handled = self.steady_message_handlers | self.occasional_message_handlers
        absent = {t.__name__ for t in handled.keys() - self.subscribed_types}
        normal_state = (
            f"Normal state learned {self.normal_state.learned_at}."
            if self.normal_state.is_known
            else "**No normal state is known**, so slow or missing topics go unnoticed. "
            "Use --learn once while all is well."
        )
        return [
            f"# Watched for {minutes:.1f} min until {datetime.now():%F %T}",
            "",
            normal_state,
            f"Moving {moving:.0f} % of the time, standing without a goal {idle:.0f} %.",
            f"Battery: {', '.join(charges) or 'not published'}. "
            f"Nodes: {len(self.present_nodes)}.",
            f"Nobody publishes, so not watched: {', '.join(sorted(absent)) or '-'}.",
        ]

    def summarize_problems(self) -> list[str]:
        """
        :return: The lines on the problems, the worst and most frequent first.
        """
        ordered = sorted(
            self.problems.problems.values(), key=lambda p: (-p.severity, -p.count)
        )
        return [
            "",
            "## Problems",
            "| Severity | Open | Times | Seconds | Last text |",
            "|---|---|---|---|---|",
            *(
                f"| {p.severity.name} | {'yes' if p.began is not None else ''} | "
                f"{p.count} | {p.total_duration:.0f} | {' '.join(p.text.split())} |"
                for p in ordered
            ),
        ]

    def summarize_actions(self) -> list[str]:
        """
        :return: The lines on the goals that have ended.
        """
        rows = []
        for name, action in self.actions.items():
            outcomes = (
                action.outcomes[status]
                for status in (
                    GoalStatus.STATUS_SUCCEEDED,
                    GoalStatus.STATUS_ABORTED,
                    GoalStatus.STATUS_CANCELED,
                )
            )
            rows.append(
                f"| {name} | {' | '.join(map(str, outcomes))} | "
                f"{statistics.median(action.durations):.1f} | "
                f"{max(action.durations):.1f} |"
            )
        return [
            "",
            "## Goals",
            "| Action | Succeeded | Aborted | Cancelled | Median, s | Longest, s |",
            "|---|---|---|---|---|---|",
            *rows,
        ]

    def summarize_topics(self) -> list[str]:
        """
        :return: The lines on the topics whose messages come regularly.
        """
        rows = []
        for topic, stream in sorted(self.steady_streams.items()):
            age = "-" if stream.age is None else f"{stream.age:.2f}"
            usual_rate = self.normal_state.rates.get(topic, "-")
            rows.append(
                f"| {topic} | {stream.compute_rate():.1f} | {usual_rate} | {age} |"
            )
        return [
            "",
            "## Topics",
            "| Topic | Per second | Usually | Age, s |",
            "|---|---|---|---|",
            *rows,
        ]


# %% command line


@dataclass(kw_only=True)
class StopSignal:
    """
    Whether this process was asked to end.
    """

    is_received: bool = False
    """
    Whether it was.
    """

    def listen(self) -> None:
        """
        Take note of the signals that ask a process to end.
        """

        def receive(signal_number: int, frame: FrameType | None) -> None:
            """
            Remember that the process has to end, whichever signal it is.
            """
            self.is_received = True

        for number in (signal.SIGINT, signal.SIGTERM):
            signal.signal(number, receive)


def parse_command_line() -> argparse.Namespace:
    """
    :return: The folder and the options.
    """
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    defaults = AlertLimits()
    parser.add_argument("folder", type=Path)
    parser.add_argument(
        "--normal",
        type=Path,
        default=Path.home() / ".local/share/hsr-monitoring/normal.json",
        help="the file the normal state is kept in",
    )
    parser.add_argument("--learn", action="store_true")
    parser.add_argument("--learning-time", type=float, default=60.0, help="seconds")
    parser.add_argument(
        "--print",
        dest="printed_severity",
        choices=[severity.name for severity in Severity],
        default=Severity.WARNING.name,
    )
    parser.add_argument(
        "--jump",
        type=float,
        default=defaults.localization_jump,
        help="correction of the localization at once, in m or rad",
    )
    parser.add_argument(
        "--tracking",
        type=float,
        default=defaults.tracking_error,
        help="distance of a joint from its target, in rad or m",
    )
    parser.add_argument(
        "--force",
        type=float,
        default=defaults.force_change,
        help="sudden change of the force at the wrist, in N",
    )
    parser.add_argument(
        "--battery",
        type=float,
        default=defaults.battery_charge,
        help="share of the charge that is low",
    )
    parser.add_argument(
        "--delay",
        type=float,
        default=defaults.message_delay,
        help="how much older than usual messages may be, in s",
    )
    return parser.parse_args()


def main() -> None:
    """
    Listen until this process is asked to end.
    """
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s",
        datefmt="%H:%M:%S",
        stream=sys.stdout,
    )
    arguments = parse_command_line()
    stop_signal = StopSignal()
    stop_signal.listen()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node("hsr_monitoring", enable_rosout=False, start_parameter_services=False)
    watcher = RobotWatcher(
        node=node,
        folder=arguments.folder,
        normal_state_file=arguments.normal,
        is_learning=arguments.learn,
        learning_time=arguments.learning_time,
        printed_severity=Severity[arguments.printed_severity],
        limits=AlertLimits(
            localization_jump=arguments.jump,
            tracking_error=arguments.tracking,
            force_change=arguments.force,
            battery_charge=arguments.battery,
            message_delay=arguments.delay,
        ),
    )
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    logger.info("listening, summary in %s", arguments.folder / OutputFile.SUMMARY)
    if not watcher.normal_state.is_known and not arguments.learn:
        logger.warning("no normal state is known, use --learn once while all is well")
    while not stop_signal.is_received:
        executor.spin_once(timeout_sec=0.5)
    watcher.write_summary()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
