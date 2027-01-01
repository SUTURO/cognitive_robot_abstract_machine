"""
Tests for watching a running robot.
"""

from __future__ import annotations

import json
import subprocess
from collections.abc import Iterator
from pathlib import Path
from types import ModuleType

import pytest

from .conftest import SkillFolder, import_script

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("control_msgs")

from action_msgs.msg import GoalStatus, GoalStatusArray  # noqa: E402
from control_msgs.msg import JointTrajectoryControllerState  # noqa: E402
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus  # noqa: E402
from geometry_msgs.msg import TransformStamped, WrenchStamped  # noqa: E402
from sensor_msgs.msg import BatteryState, JointState  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

# %% a listener without a robot


class Clock:
    """
    A monotonic clock that only goes on when it is told to.
    """

    def __init__(self) -> None:
        self.seconds = 1000.0

    def monotonic(self) -> float:
        """
        :return: The time in seconds.
        """
        return self.seconds


@pytest.fixture
def watch_robot() -> Iterator[ModuleType]:
    """
    The script.
    """
    skill = SkillFolder.HSR_MONITORING
    with import_script(skill=skill, module_name="watch_robot") as module:
        yield module


@pytest.fixture
def clock(watch_robot: ModuleType, monkeypatch: pytest.MonkeyPatch) -> Clock:
    """
    The clock the listener reads.
    """
    clock = Clock()
    monkeypatch.setattr(watch_robot.time, "monotonic", clock.monotonic)
    return clock


@pytest.fixture
def watcher(watch_robot: ModuleType, clock: Clock, tmp_path: Path):
    """
    A listener that nothing is sent to, with no normal state.
    """
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node("watcher_under_test", context=context)
    yield watch_robot.RobotWatcher(
        node=node, folder=tmp_path / "watch", normal_state_file=tmp_path / "normal.json"
    )
    node.destroy_node()
    rclpy.shutdown(context=context)


def add_steady_topic(*, watch_robot: ModuleType, watcher, topic: str) -> None:
    """
    Let the listener know a topic that has sent ten messages just now.
    """
    watcher.streams[topic] = watch_robot.Stream(is_steady=True)
    for _ in range(10):
        watcher.streams[topic].add_arrival()


def list_problems(*, watcher) -> list[str]:
    """
    :return: The keys of all problems so far.
    """
    return list(watcher.problems.problems)


# %% messages


def test_a_low_battery_is_reported(watcher):
    message = BatteryState(percentage=watcher.limits.battery_charge / 2)

    watcher.receive_battery_state(topic="/battery", message=message)

    assert list_problems(watcher=watcher) == ["battery /battery"]


@pytest.mark.parametrize(("change_share", "is_reported"), [(0.5, False), (2, True)])
def test_a_sudden_force_is_reported(
    watch_robot: ModuleType, watcher, change_share: float, is_reported: bool
):
    add_steady_topic(watch_robot=watch_robot, watcher=watcher, topic="/wrench")

    for force in (0.0, change_share * watcher.limits.force_change):
        message = WrenchStamped()
        message.wrench.force.z = force
        watcher.receive_force(topic="/wrench", message=message)

    assert bool(list_problems(watcher=watcher)) == is_reported


def test_a_joint_that_stays_off_its_target_is_reported(
    watch_robot: ModuleType, watcher, clock: Clock
):
    add_steady_topic(watch_robot=watch_robot, watcher=watcher, topic="/state")
    message = JointTrajectoryControllerState(joint_names=["wrist"])
    message.error.positions = [2 * watcher.limits.tracking_error]

    watcher.receive_controller_state(topic="/state", message=message)
    problems_at_once = list_problems(watcher=watcher)
    clock.seconds += 2 * watcher.limits.tracking_duration
    watcher.receive_controller_state(topic="/state", message=message)

    assert problems_at_once == []
    assert list_problems(watcher=watcher) == ["tracking wrist"]


def test_a_jump_of_the_localization_is_reported(watcher):
    for x in (0.0, 2 * watcher.limits.localization_jump):
        stamped = TransformStamped(child_frame_id="odom")
        stamped.header.frame_id = "map"
        stamped.transform.translation.x = x
        watcher.receive_transforms(topic="/tf", message=TFMessage(transforms=[stamped]))

    assert list_problems(watcher=watcher) == ["localization"]


def test_a_part_with_bad_diagnostics_is_reported(watcher):
    message = DiagnosticArray(
        status=[
            DiagnosticStatus(name="arm", level=DiagnosticStatus.OK),
            DiagnosticStatus(name="hand", level=DiagnosticStatus.ERROR),
        ]
    )

    watcher.receive_diagnostics(topic="/diagnostics", message=message)

    assert list_problems(watcher=watcher) == ["diagnostics hand"]


def test_only_goals_that_end_during_the_watch_are_counted(watcher):
    statuses = {1: [GoalStatus.STATUS_ABORTED], 2: [GoalStatus.STATUS_EXECUTING]}
    statuses[2].append(GoalStatus.STATUS_ABORTED)

    for number, goal_statuses in statuses.items():
        for status in goal_statuses:
            goal = GoalStatus(status=status)
            goal.goal_info.goal_id.uuid = [number] * 16
            watcher.receive_goal_states(
                topic="/move/_action/status",
                message=GoalStatusArray(status_list=[goal]),
            )

    assert watcher.actions["/move"].outcomes == {GoalStatus.STATUS_ABORTED: 1}


def test_a_usual_position_beyond_the_limits_is_no_problem(
    watch_robot: ModuleType, watcher
):
    add_steady_topic(watch_robot=watch_robot, watcher=watcher, topic="/joint_states")
    description = (
        '<robot><joint name="finger" type="revolute">'
        '<limit lower="0" upper="0.7"/></joint></robot>'
    )
    watcher.receive_robot_description(
        topic="/robot_description", message=String(data=description)
    )
    watcher.normal_state.joint_ranges["finger"] = watch_robot.JointRange(
        lower=0.1, upper=0.8
    )

    problems = []
    for position in (0.8, 0.9):
        message = JointState(name=["finger"], position=[position])
        watcher.receive_joint_state(topic="/joint_states", message=message)
        problems.append(list_problems(watcher=watcher))

    assert problems == [[], ["limit finger"]]


# %% streams


def test_topics_that_stop_together_are_one_problem(
    watch_robot: ModuleType, watcher, clock: Clock
):
    for topic in ("/tf", "/joint_states", "/force"):
        add_steady_topic(watch_robot=watch_robot, watcher=watcher, topic=topic)
    clock.seconds += 3
    watcher.streams["/force"].add_arrival()

    watcher.check_silent_topics()

    assert list_problems(watcher=watcher) == ["dropout"]


def test_nothing_ends_while_the_connection_is_lost(
    watch_robot: ModuleType, watcher, clock: Clock
):
    for topic in ("/tf", "/joint_states"):
        add_steady_topic(watch_robot=watch_robot, watcher=watcher, topic=topic)
    watcher.receive_battery_state(
        topic="/battery", message=BatteryState(percentage=0.1)
    )

    clock.seconds += 2 * watcher.limits.connection_silence
    watcher.check_connection()
    watcher.problems.close_unreported()

    open_problems = [problem.key for problem in watcher.problems.open_problems]
    assert open_problems == ["battery /battery", "connection"]


def test_the_normal_state_is_read_back(watch_robot: ModuleType, watcher):
    add_steady_topic(watch_robot=watch_robot, watcher=watcher, topic="/tf")
    watcher.seen_joint_ranges["finger"] = watch_robot.JointRange(lower=0.0, upper=1.0)

    watcher.finish_learning()

    loaded = watch_robot.NormalState.from_file(file=watcher.normal_state_file)
    assert loaded == watcher.normal_state


# %% problems


def test_a_problem_is_kept_from_its_beginning_to_its_end(
    watch_robot: ModuleType, watcher, clock: Clock
):
    for _ in range(5):
        watcher.problems.report_ongoing(
            key="late", severity=watch_robot.Severity.WARNING, text="late"
        )
        clock.seconds += 1
    clock.seconds += watcher.problems.closing_time

    watcher.problems.close_unreported()

    states = [
        json.loads(line)["state"]
        for line in watcher.problems.file.read_text().splitlines()
    ]
    assert states == ["begins", "over"]
    assert watcher.problems.problems["late"].total_duration == 4


# %% passing the alerts on


def test_the_alerts_go_on_where_they_stopped(tmp_path: Path):
    ended_process = subprocess.Popen(["true"])
    ended_process.wait()
    (tmp_path / "listener.pid").write_text(str(ended_process.pid))
    alerts = tmp_path / "alerts.log"
    outputs = []

    for line in ("first", "second"):
        with alerts.open("a") as file:
            file.write(f"{line}\n")
        script = SkillFolder.HSR_MONITORING.scripts / "alerts.sh"
        shown = subprocess.run([script, tmp_path], capture_output=True, text=True)
        outputs.append(shown.stdout.splitlines()[0])

    assert outputs == ["first", "second"]
