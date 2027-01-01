#!/usr/bin/env python3
"""
Run a demo in simulation and write down what the robot and the objects do::

    run_demo_in_simulation.py OUT.npz DEMO.py [--call main] [--options JSON]
                              [--objects NAME...]

It listens to ``MujocoSim.step_simulation``, so it sees every demo that steps its physics.
What was recorded is saved even if the demo fails.
"""

from __future__ import annotations

import argparse
import json
import logging
import runpy
import sys
from dataclasses import dataclass, field
from datetime import timedelta
from operator import methodcaller
from pathlib import Path

from typing_extensions import Any, Callable

from exceptions import NothingRecorded
from robot_track import TrackOrigin
from semantic_digital_twin.adapters.multi_sim import MujocoSim
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from track_recorder import TrackRecorder

logger = logging.getLogger(__name__)

# %% recording


@dataclass(kw_only=True)
class DemoRecorder:
    """
    Records the simulation a demo steps.
    """

    robot_frames: list[str]
    """
    The frames of the robot to record, seen from its base.
    """

    objects: list[str]
    """
    The bodies to record in the world.
    """

    sampling_period: float
    """
    The time in seconds between two recorded moments.
    """

    seconds: float = 0.0
    """
    The simulated time that has passed.
    """

    track_recorder: TrackRecorder | None = field(default=None, init=False)
    """
    What writes the run down; none before the first step.
    """

    def record_step(self, *, simulation: MujocoSim, duration: timedelta) -> None:
        """
        :param simulation: The simulation that was stepped.
        :param duration: By how much.
        """
        if self.track_recorder is None:
            world = simulation.world
            [robot] = world.get_semantic_annotations_by_type(
                semantic_annotation_type=AbstractRobot
            )
            self.track_recorder = TrackRecorder(
                world=world,
                robot=robot,
                robot_frames=self.robot_frames,
                objects=self.objects,
            )
            self.track_recorder.record(seconds=self.seconds)
        self.seconds += duration.total_seconds()
        last_recorded = self.track_recorder.times[-1]
        # a little less than the period, since the sum of the steps is not exact
        if self.seconds - last_recorded > 0.999 * self.sampling_period:
            self.track_recorder.record(seconds=self.seconds)

    def listen(self) -> None:
        """
        Record every simulation that is stepped in this process from now on.
        """
        step_simulation: Callable[..., None] = MujocoSim.step_simulation

        def step_and_record(simulation: MujocoSim, *, duration: timedelta) -> None:
            """
            Step the simulation as usual, and record what came of it.
            """
            step_simulation(simulation, duration=duration)
            self.record_step(simulation=simulation, duration=duration)

        MujocoSim.step_simulation = step_and_record


# %% the demo


@dataclass(kw_only=True)
class Demo:
    """
    A demo in a file.
    """

    file: Path
    """
    The Python file.
    """

    callable_name: str
    """
    The function to call, or ``Class.method``.
    """

    options: dict[str, Any]
    """
    The keyword arguments for the function or the class.
    """

    def run(self) -> None:
        """
        Run the demo in this process, its folder on the path for its own modules.
        """
        sys.path.insert(0, str(self.file.parent.resolve()))
        name, _, method = self.callable_name.partition(".")
        module = runpy.run_path(str(self.file), run_name=self.file.stem)
        result = module[name](**self.options)
        if method:
            methodcaller(method)(result)


# %% command line


def main() -> None:
    """
    Run the demo and save its track.
    """
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("out", type=Path)
    parser.add_argument("demo", type=Path)
    parser.add_argument("--call", default="main", help="a function, or Class.method")
    parser.add_argument("--options", type=json.loads, default={})
    parser.add_argument("--objects", nargs="*", default=[], help="bodies to record")
    parser.add_argument(
        "--frames", nargs="*", default=["hand_palm_link", "head_rgbd_sensor_link"]
    )
    parser.add_argument("--rate", type=float, default=50, help="moments per second")
    arguments = parser.parse_args()
    demo = Demo(
        file=arguments.demo, callable_name=arguments.call, options=arguments.options
    )
    recorder = DemoRecorder(
        robot_frames=arguments.frames,
        objects=arguments.objects,
        sampling_period=1 / arguments.rate,
    )
    recorder.listen()
    try:
        demo.run()
    finally:
        # the track up to a failure is what shows why the demo failed
        if recorder.track_recorder is not None:
            origin = TrackOrigin(source=str(arguments.demo))
            recorder.track_recorder.to_track(origin=origin).save(file=arguments.out)
            logger.info("%.1f s recorded in %s", recorder.seconds, arguments.out)
    if recorder.track_recorder is None:
        raise NothingRecorded(demo=arguments.demo)


if __name__ == "__main__":
    main()
