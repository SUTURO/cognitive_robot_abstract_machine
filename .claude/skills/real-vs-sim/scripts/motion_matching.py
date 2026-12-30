"""
Matching two runs of different speed where the robot is at the same point of its motion.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from exceptions import NothingMoves
from robot_track import RobotTrack


@dataclass(kw_only=True)
class TimeMatch:
    """
    Which moments of two runs belong together.
    """

    real_times: np.ndarray
    """
    Moments of the real run, up to where the simulated one ends.
    """

    simulated_times: np.ndarray
    """
    The moment of the simulated run that belongs to each.
    """


@dataclass(kw_only=True)
class MotionMatcher:
    """
    Matches runs by dynamic time warping over the joints and the path of the base.
    """

    real: RobotTrack
    """
    The run on the robot.
    """

    simulated: RobotTrack
    """
    The run in simulation, which may end early.
    """

    sample_count: int = 700
    """
    How many moments of each run are matched.
    """

    smallest_motion: float = 0.05
    """
    The motion, in radians or metres, from which a joint or the base is used.
    """

    waiting_cost: float = 0.01
    """
    What it costs that one run goes on while the other stands still, so that stillness
    is shared out evenly.
    """

    poor_fit: float = 0.05
    """
    The mean cost per moment from which the simulated run is taken to have ended early.
    """

    ignored_joints: tuple[str, ...] = (
        "base_roll_joint",
        "base_l_drive_wheel_joint",
        "base_r_drive_wheel_joint",
    )
    """
    Joints that describe the drive of the base, which its path already does.
    """

    def match_times(self) -> TimeMatch:
        """
        :return: The moments that belong together.
        """
        real_times = np.linspace(
            self.real.times[0], self.real.times[-1], self.sample_count
        )
        simulated_times = np.linspace(
            self.simulated.times[0], self.simulated.times[-1], self.sample_count
        )
        real, simulated = self.compute_features(
            real=self.real.interpolate(times=real_times),
            simulated=self.simulated.interpolate(times=simulated_times),
        )
        costs = np.linalg.norm(real[:, None] - simulated[None], axis=2)
        pairs = self.find_cheapest_path(costs=costs)
        matched = [
            simulated_times[pairs[pairs[:, 0] == row, 1]].mean()
            for row in range(pairs[-1, 0] + 1)
        ]
        return TimeMatch(
            real_times=real_times[: len(matched)], simulated_times=np.array(matched)
        )

    def compute_features(
        self, *, real: RobotTrack, simulated: RobotTrack
    ) -> tuple[np.ndarray, np.ndarray]:
        """
        :param real: The real run at the matched moments.
        :param simulated: The simulated run at the matched moments.
        :return: What the runs are matched by, one row per moment and one column per
            quantity, each scaled by its range in the real run.
        """
        excluded = {*self.ignored_joints, *simulated.origin.undriven_joints}
        shared = sorted(real.joints.keys() & simulated.joints.keys() - excluded)
        pairs = [
            (real.joints[name] / extent, simulated.joints[name] / extent)
            for name in shared
            if (extent := np.ptp(real.joints[name])) > self.smallest_motion
        ]
        if real.base_poses is not None and simulated.base_poses is not None:
            path = real.base_poses.positions[:, :2]
            extent = np.ptp(path, axis=0).max()
            if extent > self.smallest_motion:
                simulated_path = simulated.base_poses.positions[:, :2]
                pairs += zip(path.T / extent, simulated_path.T / extent)
        if not pairs:
            raise NothingMoves(smallest_motion=self.smallest_motion)
        real_columns, simulated_columns = zip(*pairs)
        return np.column_stack(real_columns), np.column_stack(simulated_columns)

    def find_cheapest_path(self, *, costs: np.ndarray) -> np.ndarray:
        """
        :param costs: How different each real moment is from each simulated one.
        :return: The pairs of moments from the start to the end, one pair per row.
        """
        size = self.sample_count
        # a border of infinite cost stands for the moments before the start
        totals = np.full((size + 1, size + 1), np.inf)
        totals[0, 0] = 0
        steps = np.array([[1, 1], [1, 0], [0, 1]])
        choices = np.zeros((size, size), dtype=int)
        for row in range(size):
            for column in range(size):
                before = (
                    totals[row, column],
                    totals[row, column + 1] + self.waiting_cost,
                    totals[row + 1, column] + self.waiting_cost,
                )
                choice = int(np.argmin(before))
                choices[row, column] = choice
                totals[row + 1, column + 1] = before[choice] + costs[row, column]
        position = np.array([self.find_last_row(totals=totals[1:, -1]), size - 1])
        path = [position]
        while position.any():
            position = position - steps[choices[tuple(position)]]
            path.append(position)
        return np.array(path[::-1])

    def find_last_row(self, *, totals: np.ndarray) -> int:
        """
        :param totals: The cost of matching the whole simulated run with the real one up
            to each moment.
        :return: The real moment at which the simulated run ends.
        """
        last = self.sample_count - 1
        if totals[-1] / self.sample_count <= self.poor_fit:
            return last
        unmatched = last - np.arange(self.sample_count)
        return int(np.argmin(totals + self.poor_fit * unmatched))
