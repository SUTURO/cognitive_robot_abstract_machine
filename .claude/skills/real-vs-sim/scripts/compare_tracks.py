#!/usr/bin/env python3
"""
Compare a real run with a simulated one: goals, then events, then joints and poses::

    compare_tracks.py REAL.npz SIM.npz [OUT_FOLDER] [--goals FILE.json]
                      [--align time|motion]

``--align time`` is for runs on the same clock, as after ``follow_recording.py``.
``--align motion`` matches the runs where the robot is at the same point of its motion.

The goals are a list of objects::

    name            the goal, in plain words
    real, sim       what came out: true or false, a text, a number or a list of numbers,
                    null if it is not known
    within          the largest difference of numbers that counts as the same
    real_known_to   how exactly the real numbers were measured
"""

from __future__ import annotations

import argparse
import json
import logging
import sys
from dataclasses import dataclass, field
from enum import StrEnum
from pathlib import Path

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
from typing_extensions import Any

from motion_matching import MotionMatcher
from robot_track import FrameOrigin, RobotTrack

logger = logging.getLogger(__name__)

# %% names


class Alignment(StrEnum):
    """
    How the moments of the two runs are brought together.
    """

    TIME = "time"
    """
    Both runs have the clock of the robot.
    """

    MOTION = "motion"
    """
    The robot is at the same point of its motion.
    """


class Verdict(StrEnum):
    """
    Whether a goal turned out the same in both runs.
    """

    SAME = "same"
    """
    It did, also at the limits of how exactly the real value is known.
    """

    DIFFERENT = "**different**"
    """
    It did not, also at the limits of how exactly the real value is known.
    """

    UNCERTAIN = "can't tell, measured too coarsely"
    """
    It depends on where in its uncertainty the real value lies.
    """

    UNKNOWN = "**unknown**"
    """
    A value is missing.
    """


# %% goals


@dataclass(kw_only=True)
class GoalComparison:
    """
    What became of one goal in both runs.
    """

    name: str
    """
    The goal, in plain words.
    """

    real: Any
    """
    The outcome on the robot: a truth value, a text, a number or a list of numbers.
    """

    simulated: Any
    """
    The outcome in simulation.
    """

    tolerance: float = 0.0
    """
    The largest difference of numbers that counts as the same.
    """

    real_uncertainty: float = 0.0
    """
    How far the real numbers may be off.
    """

    @classmethod
    def from_json(cls, *, data: dict[str, Any]) -> GoalComparison:
        """
        :param data: An entry of the goals file.
        """
        return cls(
            name=data["name"],
            real=data["real"],
            simulated=data["sim"],
            tolerance=data.get("within", 0.0),
            real_uncertainty=data.get("real_known_to", 0.0),
        )

    @property
    def difference(self) -> float | None:
        """
        How far the numbers lie apart; none for outcomes that are not numbers.
        """
        if self.real is None or self.simulated is None:
            return None
        if isinstance(self.real, (bool, str)):
            return None
        return float(np.linalg.norm(np.subtract(self.real, self.simulated)))

    @property
    def verdict(self) -> Verdict:
        """
        Whether the goal turned out the same.
        """
        if self.real is None or self.simulated is None:
            return Verdict.UNKNOWN
        if self.difference is None:
            is_same = self.real == self.simulated
            return Verdict.SAME if is_same else Verdict.DIFFERENT
        if self.difference + self.real_uncertainty <= self.tolerance:
            return Verdict.SAME
        if self.difference - self.real_uncertainty > self.tolerance:
            return Verdict.DIFFERENT
        return Verdict.UNCERTAIN

    def to_table_row(self) -> str:
        """
        :return: The Markdown table row.
        """
        difference = "-" if self.difference is None else f"{self.difference:.3g}"
        return (
            f"| {self.name} | {self.real} | {self.simulated} | {difference} | "
            f"{self.tolerance:g} | {self.real_uncertainty:g} | {self.verdict} |"
        )


# %% details


@dataclass(kw_only=True)
class Deviation:
    """
    How far one quantity of the simulated run is from the real one over time.
    """

    name: str
    """
    The quantity.
    """

    unit: str
    """
    The unit of its values.
    """

    values: np.ndarray
    """
    The deviation at each moment, never negative.
    """

    limit: float
    """
    The deviation from which it is marked.
    """

    delay: float | None = None
    """
    How much later the simulation does the same, in seconds; none if it is unknown.
    """

    def to_table_row(self, *, times: np.ndarray) -> str:
        """
        :param times: The moments of the values, in seconds.
        :return: The Markdown table row.
        """
        median, upper, largest = np.percentile(self.values, [50, 95, 100])
        marked = times[self.values > self.limit]
        first = f"**{marked[0]:.1f} s**" if len(marked) else "-"
        delay = "-" if self.delay is None else f"{self.delay:+.2f} s"
        return (
            f"| {self.name} | {median:.2f} {self.unit} | {upper:.2f} | {largest:.2f} | "
            f"{delay} | {self.limit:g} | {first} |"
        )


@dataclass(kw_only=True)
class RunComparison:
    """
    A real and a simulated run, brought together moment by moment.
    """

    real: RobotTrack
    """
    The run on the robot.
    """

    simulated: RobotTrack
    """
    The run in simulation.
    """

    alignment: Alignment
    """
    How the moments of the runs are brought together.
    """

    position_limit: float = 10.0
    """
    The distance in millimetres from which a deviation is marked.
    """

    angle_limit: float = 2.0
    """
    The angle in degrees from which a deviation is marked.
    """

    longest_event_shift: float = 2.0
    """
    How far, in seconds, an event may lie from where it is expected to still be the same.
    """

    times: np.ndarray = field(init=False)
    """
    The compared moments of the real run.
    """

    simulated_times: np.ndarray = field(init=False)
    """
    The moment of the simulated run that belongs to each.
    """

    aligned_real: RobotTrack = field(init=False)
    """
    The real run at the compared moments.
    """

    aligned_simulated: RobotTrack = field(init=False)
    """
    The simulated run at the moments that belong to them.
    """

    def __post_init__(self) -> None:
        """
        Bring the moments of the runs together.
        """
        times = self.real.times
        if self.alignment == Alignment.MOTION:
            match = MotionMatcher(
                real=self.real, simulated=self.simulated
            ).match_times()
            self.times = times[times <= match.real_times[-1]]
            self.simulated_times = np.interp(
                self.times, match.real_times, match.simulated_times
            )
        else:
            simulated = self.simulated.times
            self.times = times[(times >= simulated[0]) & (times <= simulated[-1])]
            self.simulated_times = self.times
        self.aligned_real = self.real.interpolate(times=self.times)
        self.aligned_simulated = self.simulated.interpolate(times=self.simulated_times)

    @property
    def shared_joints(self) -> list[str]:
        """
        The joints both runs know and that something drives in the simulation.
        """
        shared = self.real.joints.keys() & self.simulated.joints.keys()
        return sorted(shared - set(self.simulated.origin.undriven_joints))

    # %% events

    def log_events(self) -> None:
        """
        Print the table of when each event happens in the runs.
        """
        logger.info("## Events\n")
        logger.info("| Event | Real, s | Simulated, s | Expected there, s |")
        logger.info("|---|---|---|---|")
        remaining = self.simulated.find_events()
        for real_event in self.real.find_events():
            row = f"| {real_event.event} | {real_event.seconds:.1f}"
            if real_event.seconds > self.times[-1]:
                logger.info("%s | **not reached** | - |", row)
                continue
            expected = np.interp(real_event.seconds, self.times, self.simulated_times)
            candidates = [
                event
                for event in remaining
                if event.event == real_event.event
                and abs(event.seconds - expected) <= self.longest_event_shift
            ]
            if not candidates:
                logger.info("%s | **does not happen** | %.1f |", row, expected)
                continue
            nearest = min(candidates, key=lambda event: abs(event.seconds - expected))
            remaining.remove(nearest)
            logger.info("%s | %.1f | %.1f |", row, nearest.seconds, expected)
        for event in remaining:
            logger.info(
                "| %s | **does not happen** | %.1f | - |", event.event, event.seconds
            )

    # %% deviations

    def compute_deviations(self) -> list[Deviation]:
        """
        :return: The deviation of every quantity both runs know.
        """
        deviations = [self.compute_joint_deviation(joint=j) for j in self.shared_joints]
        base_prefix = FrameOrigin.BASE.frame_key(frame="")
        for key in self.aligned_real.frames:
            deviations += self.compute_frame_deviations(key=key, simulated_key=key)
            if key.startswith(base_prefix):
                frame = key.removeprefix(base_prefix)
                deviations += self.compute_frame_deviations(
                    key=key, simulated_key=FrameOrigin.MODEL.frame_key(frame=frame)
                )
        return deviations

    def compute_joint_deviation(self, *, joint: str) -> Deviation:
        """
        :param joint: A joint both runs know.
        :return: How far its positions lie apart.
        """
        real = self.aligned_real.joints[joint]
        simulated = self.aligned_simulated.joints[joint]
        # the lift is the only joint of the HSR that slides
        is_sliding = "lift" in joint
        difference = np.abs(real - simulated)
        return Deviation(
            name=joint,
            unit="mm" if is_sliding else "deg",
            values=1000 * difference if is_sliding else np.degrees(difference),
            limit=self.position_limit if is_sliding else self.angle_limit,
            delay=self.estimate_delay(real=real, simulated=simulated),
        )

    def compute_frame_deviations(
        self, *, key: str, simulated_key: str
    ) -> list[Deviation]:
        """
        :param key: The key of a frame in the real run.
        :param simulated_key: The key of what it is compared with.
        :return: How far positions and orientations lie apart; nothing if the simulated
            run lacks the frame.
        """
        if simulated_key not in self.aligned_simulated.frames:
            return []
        real = self.aligned_real.frames[key]
        simulated = self.aligned_simulated.frames[simulated_key]
        return [
            Deviation(
                name=f"{simulated_key}, position",
                unit="mm",
                values=1000 * real.distances(other=simulated),
                limit=self.position_limit,
            ),
            Deviation(
                name=f"{simulated_key}, direction",
                unit="deg",
                values=np.degrees(real.angles_between(other=simulated)),
                limit=self.angle_limit,
            ),
        ]

    def estimate_delay(
        self,
        *,
        real: np.ndarray,
        simulated: np.ndarray,
        longest_delay: float = 0.5,
        smallest_motion: float = 0.05,
    ) -> float | None:
        """
        :param real: The positions of a joint in the real run.
        :param simulated: Its positions in the simulated run.
        :param longest_delay: The longest delay in seconds that is looked for.
        :param smallest_motion: The motion the joint has to make for a delay to show.
        :return: How much later the simulation does the same, in seconds; none if no
            delay explains the difference, or if the runs do not share a clock.
        """
        times = np.arange(self.times[0] + 1, self.times[-1] - 1, 0.01)
        is_still = np.ptp(real) < smallest_motion
        if self.alignment == Alignment.MOTION or is_still or len(times) < 100:
            return None
        delays = np.arange(-longest_delay, longest_delay + 0.005, 0.01)
        expected = np.interp(times, self.times, real)
        errors = [
            np.mean((expected - np.interp(times + d, self.times, simulated)) ** 2)
            for d in delays
        ]
        best = int(np.argmin(errors))
        is_at_border = best in (0, len(delays) - 1)
        return None if is_at_border else float(delays[best])

    def log_deviations(self) -> None:
        """
        Print the table of all deviations, and what was not compared.
        """
        logger.info("\n## Joints and poses\n")
        logger.info(
            "| What | Median | 95 % below | Largest | Simulation late by | Marked from | "
            "First marked at |"
        )
        logger.info("|---|---|---|---|---|---|---|")
        for deviation in self.compute_deviations():
            logger.info(deviation.to_table_row(times=self.times))
        unshared = self.real.joints.keys() ^ self.simulated.joints.keys()
        logger.info("\nOnly in one run: %s", ", ".join(sorted(unshared)) or "nothing")
        undriven = ", ".join(self.simulated.origin.undriven_joints)
        logger.info("Not driven in the simulation: %s", undriven or "nothing")
        if self.simulated.origin.is_pulled_onto_path:
            logger.info(
                "The simulated base was pulled onto the recorded path, so its small "
                "deviation is no finding."
            )
        logger.info(
            "Poses of robot parts in a bag are computed from joint angles, not measured: "
            "agreement does not show where the real hand was."
        )

    # %% picture

    def save_plot(self, *, file: Path) -> None:
        """
        :param file: The picture to write, with every joint that moves and the path of
            every frame in the world.
        """
        panels = {
            joint: (
                self.aligned_real.joints[joint],
                self.aligned_simulated.joints[joint],
            )
            for joint in self.shared_joints
            if np.ptp(self.aligned_real.joints[joint]) > 0.05
        }
        world_prefix = FrameOrigin.WORLD.frame_key(frame="")
        shared = self.aligned_real.frames.keys() & self.aligned_simulated.frames.keys()
        for key in sorted(key for key in shared if key.startswith(world_prefix)):
            real = self.aligned_real.frames[key].positions
            simulated = self.aligned_simulated.frames[key].positions
            for column, axis_name in enumerate("xyz"):
                if np.ptp(real[:, column]) > 0.01:
                    panels[f"{key} {axis_name}, m"] = (
                        real[:, column],
                        simulated[:, column],
                    )
        row_count = max(1, len(panels))
        matplotlib.use("Agg")
        figure, axes = plt.subplots(
            row_count, 1, figsize=(11, 2.1 * row_count), sharex=True, squeeze=False
        )
        events = self.real.find_events()
        for axis, (title, (real, simulated)) in zip(axes[:, 0], panels.items()):
            axis.plot(self.times, real, color="#2a78d6", label="real")
            axis.plot(
                self.times, simulated, color="#eb6834", ls="--", label="simulated"
            )
            axis.set_title(title, loc="left", fontsize=9)
            axis.grid(alpha=0.25)
            for event in events:
                axis.axvline(event.seconds, color="#888888", lw=0.8)
            axis.legend(loc="upper right", ncols=2, frameon=False)
        axes[-1, 0].set_xlabel("time on the robot, s")
        figure.tight_layout()
        figure.savefig(file, dpi=90)


# %% command line


def log_goals(*, file: Path) -> None:
    """
    Print the table of the goals.

    :param file: The goals file.
    """
    logger.info("## Goals\n")
    logger.info(
        "| Goal | Real | Simulated | Difference | Allowed | Real known to | Result |"
    )
    logger.info("|---|---|---|---|---|---|---|")
    for entry in json.loads(file.read_text()):
        logger.info(GoalComparison.from_json(data=entry).to_table_row())
    logger.info("")


def main() -> None:
    """
    Print the comparison, and draw it if a folder is given.
    """
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("real", type=Path)
    parser.add_argument("simulated", type=Path)
    parser.add_argument("out", type=Path, nargs="?")
    parser.add_argument(
        "--align", type=Alignment, choices=list(Alignment), default=Alignment.TIME
    )
    parser.add_argument("--goals", type=Path)
    parser.add_argument("--position", type=float, default=10.0, help="in millimetres")
    parser.add_argument("--angle", type=float, default=2.0, help="in degrees")
    arguments = parser.parse_args()
    if arguments.goals:
        log_goals(file=arguments.goals)
    comparison = RunComparison(
        real=RobotTrack.from_file(file=arguments.real),
        simulated=RobotTrack.from_file(file=arguments.simulated),
        alignment=arguments.align,
        position_limit=arguments.position,
        angle_limit=arguments.angle,
    )
    if comparison.times[-1] < comparison.real.times[-1] - 1:
        logger.info(
            "**The simulated run is over at %.1f of %.1f s**; only the part before is "
            "compared.\n",
            comparison.times[-1],
            comparison.real.times[-1],
        )
    comparison.log_events()
    comparison.log_deviations()
    if arguments.out:
        arguments.out.mkdir(parents=True, exist_ok=True)
        picture = arguments.out / "compared.png"
        comparison.save_plot(file=picture)
        logger.info("\nPicture: %s", picture)


if __name__ == "__main__":
    main()
