"""
Tests for turning the base on the spot, so a localization sees the surroundings from
more than one heading.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import pytest

from ...plan_running import expand, robot_executor, run_plan, statechart_of

from coraplex.robot_plans.actions.core.exceptions import (
    SweepCountNotPositive,
    TurningAngleOutOfRange,
)
from coraplex.robot_plans.actions.core.navigation import LocalizeAction
from cramph.executor import NoPacing
from semantic_digital_twin.robots.robot_parts import AbstractRobot

# %% observing the base


@dataclass(kw_only=True)
class BaseMotionRecorder(NoPacing):
    """
    Records where the base of a robot stands after every tick, relative to where it
    stood when the recorder was made.
    """

    robot: AbstractRobot
    """
    The robot whose base is observed.
    """

    world_T_start: np.ndarray = field(init=False)
    """
    Where the base stood when the recorder was made.
    """

    headings: list[float] = field(default_factory=list, init=False)
    """
    How far the base was turned from its first heading after each tick, in radians.
    """

    distances: list[float] = field(default_factory=list, init=False)
    """
    How far the base was from its first position after each tick, in meters.
    """

    def __post_init__(self) -> None:
        self.world_T_start = self.robot.root.global_transform.to_np()

    def sleep(self) -> None:
        start_T_base = (
            np.linalg.inv(self.world_T_start) @ self.robot.root.global_transform.to_np()
        )
        self.headings.append(float(np.arctan2(start_T_base[1, 0], start_T_base[0, 0])))
        self.distances.append(float(np.linalg.norm(start_T_base[:3, 3])))


# %% planning the turns


@pytest.mark.parametrize(
    "sweep_count, expected_turns",
    [(1, [0.3, -0.6, 0.3]), (2, [0.3, -0.6, 0.6, -0.6, 0.3])],
)
def test_turns_sweep_from_left_to_right_and_back_to_the_start(
    sweep_count: int, expected_turns: list[float]
) -> None:
    """
    Every sweep goes from the left side to the right one, and the last turn ends at the
    heading the first one started from.
    """
    action = LocalizeAction(turning_angle=0.3, sweep_count=sweep_count)

    assert action.turns == pytest.approx(expected_turns)


def test_every_turn_takes_the_threshold_of_the_action(hsr_apartment_context) -> None:
    """
    On the real robot, which is driven instead of put at a pose, every turn ends within
    the threshold the localization was given.
    """
    _, _, extensions = hsr_apartment_context
    action = LocalizeAction(
        position_threshold=2 * LocalizeAction.position_threshold,
        orientation_threshold=2 * LocalizeAction.orientation_threshold,
    )

    statechart_of(robot_executor(extensions), action)

    assert [
        (turn.position_threshold, turn.orientation_threshold) for turn in action.nodes
    ] == [(action.position_threshold, action.orientation_threshold)] * len(action.turns)


# %% turning the base


def test_the_base_turns_to_both_sides_on_the_spot_and_back(
    hsr_apartment_context,
) -> None:
    """
    Driven by the controller, the base turns to its left, then to its right, and ends at
    the heading it started from without leaving its place.
    """
    _, robot, extensions = hsr_apartment_context
    action = LocalizeAction(position_threshold=0.01, orientation_threshold=0.01)
    recorder = BaseMotionRecorder(robot=robot)
    # Each turn starts where the last one stopped, so their deviations add up.
    heading_tolerance = len(action.turns) * action.orientation_threshold
    distance_tolerance = len(action.turns) * action.position_threshold

    run_plan(action, extensions, plan_adaptations=[], pacer=recorder)

    assert max(recorder.headings) == pytest.approx(
        action.turning_angle, abs=heading_tolerance
    )
    assert min(recorder.headings) == pytest.approx(
        -action.turning_angle, abs=heading_tolerance
    )
    assert np.argmax(recorder.headings) < np.argmin(recorder.headings)
    assert recorder.headings[-1] == pytest.approx(0.0, abs=heading_tolerance)
    assert max(recorder.distances) == pytest.approx(0.0, abs=distance_tolerance)


# %% rejecting sweeps that cannot be driven


@pytest.mark.parametrize("turning_angle", [-0.3, 0.0, np.pi / 2])
def test_a_turning_angle_out_of_range_is_rejected(
    hsr_apartment_context, turning_angle: float
) -> None:
    """
    The base has to turn to each side by more than nothing and less than a quarter turn.
    """
    _, _, extensions = hsr_apartment_context

    with pytest.raises(TurningAngleOutOfRange):
        expand(LocalizeAction(turning_angle=turning_angle), extensions)


@pytest.mark.parametrize("sweep_count", [-1, 0])
def test_a_sweep_count_below_one_is_rejected(
    hsr_apartment_context, sweep_count: int
) -> None:
    """
    A localization that never sweeps the base is refused.
    """
    _, _, extensions = hsr_apartment_context

    with pytest.raises(SweepCountNotPositive):
        expand(LocalizeAction(sweep_count=sweep_count), extensions)
