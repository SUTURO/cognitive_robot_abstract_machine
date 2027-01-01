#!/usr/bin/env python3
"""
Let the simulated HSR follow a recorded motion in MuJoCo::

    follow_recording.py REAL.npz SIM.npz [--scene FILE.py --objects NAME...]

The physics advances by the time that passed on the robot, however long that takes. The
scene file has ``build_scene() -> World`` without a robot. Frames that begin with
``model>`` are where the model puts them for the recorded joints, without physics.
"""

from __future__ import annotations

import argparse
import logging
import runpy
import sys
import time
from dataclasses import dataclass, field, replace
from datetime import timedelta
from pathlib import Path

import numpy as np

from poses import PoseSeries
from robot_track import FrameOrigin, RobotTrack
from semantic_digital_twin.adapters.multi_sim import MujocoSim
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import (
    ActiveConnection1DOF,
    OmniDrive,
)
from semantic_digital_twin.world_description.world_entity import Body
from track_recorder import TrackRecorder

logger = logging.getLogger(__name__)

# %% the recorded path of the base


@dataclass(kw_only=True)
class BasePath:
    """
    The path the real base drove.
    """

    poses: np.ndarray
    """
    X and y in metres and the yaw angle in radians, one row per moment.
    """

    velocities: np.ndarray
    """
    Their changes per second.
    """

    gain: float
    """
    How firmly the simulated base is pulled back onto the path, per second.
    """

    @classmethod
    def from_track(cls, *, track: RobotTrack, gain: float) -> BasePath:
        """
        :param track: The recorded run, whose base poses are known.
        :param gain: How firmly the base is pulled back.
        """
        base = track.base_poses
        poses = np.column_stack([base.positions[:, :2], base.yaw_angles])
        velocities = np.gradient(poses, track.times, axis=0)
        return cls(poses=poses, velocities=velocities, gain=gain)

    def compute_velocity(self, *, row: int, base_matrix: np.ndarray) -> np.ndarray:
        """
        :param row: The moment of the recording.
        :param base_matrix: Where the simulated base is.
        :return: The velocity to command, forwards, to the left and turning, in the frame
            of the base.
        """
        yaw = np.arctan2(base_matrix[1, 0], base_matrix[0, 0])
        error = self.poses[row] - [*base_matrix[:2, 3], yaw]
        error[2] = np.remainder(error[2] + np.pi, 2 * np.pi) - np.pi
        x, y, turning = self.velocities[row] + self.gain * error
        return np.array(
            [
                np.cos(yaw) * x + np.sin(yaw) * y,
                -np.sin(yaw) * x + np.cos(yaw) * y,
                turning,
            ]
        )


# %% following


@dataclass(kw_only=True)
class RecordingFollower:
    """
    Drives a simulated robot along a recorded motion.
    """

    recording: RobotTrack
    """
    The motion to follow, at the moments the servos get new targets.
    """

    world: World
    """
    The scene with the robot.
    """

    robot: AbstractRobot
    """
    The robot in it.
    """

    recorder: TrackRecorder
    """
    What writes down the simulated run.
    """

    base_gain: float = 2.0
    """
    How firmly the base is pulled back onto the recorded path, per second; at 0 it only
    gets the recorded velocity.
    """

    settling_time: float = 1.0
    """
    How long the robot stands still before the start, in seconds.
    """

    largest_limit_violation: float = 0.005
    """
    How far, in radians or metres, a recorded position may lie outside the model's
    limits without being reported.
    """

    targets: dict[str, np.ndarray] = field(init=False)
    """
    The positions the servo of each joint gets.
    """

    def __post_init__(self) -> None:
        """
        Compute the targets of the joints that a servo drives.
        """
        driven = {dof.id for a in self.world.actuators for dof in a.dofs}
        self.targets = {
            name: self.limit_positions(name=name, connection=connection)
            for name, connection in self.recorder.connections.items()
            if name in self.recording.joints and connection.raw_dof.id in driven
        }

    @property
    def undriven_joints(self) -> list[str]:
        """
        The recorded joints of the model that no servo drives.
        """
        shared = self.recording.joints.keys() & self.recorder.connections.keys()
        return sorted(shared - self.targets.keys())

    def limit_positions(
        self, *, name: str, connection: ActiveConnection1DOF
    ) -> np.ndarray:
        """
        A servo ignores a target outside the model's limits, which would leave the joint
        where it was.

        :return: The recorded positions of the joint, moved into its limits.
        """
        limits = connection.raw_dof.limits
        recorded = self.recording.joints[name]
        limited = np.clip(recorded, limits.lower.position, limits.upper.position)
        violations = np.abs(limited - recorded)
        if violations.max() > self.largest_limit_violation:
            logger.warning(
                "%s: the real joint goes %.3f beyond the limits of the model, in %.0f %% "
                "of the time",
                name,
                violations.max(),
                100 * np.mean(violations > self.largest_limit_violation),
            )
        return limited

    def set_joint_targets(self, *, row: int) -> None:
        """
        :param row: The moment of the recording whose positions the servos get.
        """
        for name, positions in self.targets.items():
            dof = self.recorder.connections[name].raw_dof
            self.world.state[dof.id].position = positions[row]

    def place_robot_at_start(self, *, path: BasePath | None) -> None:
        """
        :param path: The path of the base; none leaves the base where it is.
        """
        self.set_joint_targets(row=0)
        if path is not None:
            drive = self.robot.root.parent_connection
            for dof, position in zip((drive.x, drive.y, drive.yaw), path.poses[0]):
                self.world.state[dof.id].position = position
        self.world.notify_state_change()

    def compute_model_frames(self) -> dict[str, PoseSeries]:
        """
        :return: Where the model puts the recorded frames of the robot for the recorded
            joints.
        """
        base_prefix = FrameOrigin.BASE.frame_key(frame="")
        observed = {
            key.removeprefix(base_prefix): pose
            for key, pose in self.recorder.observed_poses.items()
            if key.startswith(base_prefix)
        }
        matrices: dict[str, list[np.ndarray]] = {frame: [] for frame in observed}
        for row in range(len(self.recording.times)):
            self.set_joint_targets(row=row)
            self.world.notify_state_change()
            for frame, pose in observed.items():
                matrix = self.world.compute_forward_kinematics_np(
                    root=pose.root, tip=pose.tip
                )
                matrices[frame].append(np.array(matrix))
        return {
            FrameOrigin.MODEL.frame_key(frame=frame): PoseSeries.from_matrices(
                matrices=values
            )
            for frame, values in matrices.items()
        }

    def advance(
        self, *, simulation: MujocoSim, row: int, velocity: np.ndarray, seconds: float
    ) -> None:
        """
        :param simulation: The simulation to advance.
        :param row: The moment of the recording the joints aim for.
        :param velocity: The velocity of the base in its own frame.
        :param seconds: How far to advance the physics.
        """
        self.set_joint_targets(row=row)
        drive = self.robot.root.parent_connection
        if isinstance(drive, OmniDrive):
            dofs = (drive.x_velocity, drive.y_velocity, drive.yaw)
            for dof, speed in zip(dofs, velocity):
                self.world.state[dof.id].velocity = speed
        self.world.notify_state_change()
        simulation.step_simulation(duration=timedelta(seconds=seconds))

    def follow(self) -> RobotTrack:
        """
        :return: What the simulated robot did, with the times of the recording.
        """
        times = self.recording.times
        path = None
        if self.recording.base_poses is not None:
            path = BasePath.from_track(track=self.recording, gain=self.base_gain)
        model_frames = self.compute_model_frames()
        self.place_robot_at_start(path=path)
        simulation = MujocoSim(world=self.world, headless=True)
        simulation.start_stepped_simulation()
        step_size = simulation.simulator.step_size
        # whole steps counted from the start, so that rounding never adds up
        steps = np.diff(np.round((times - times[0]) / step_size))
        standing = np.zeros(3)
        self.advance(
            simulation=simulation, row=0, velocity=standing, seconds=self.settling_time
        )
        for row, step_count in enumerate(steps):
            self.recorder.record(seconds=times[row])
            velocity = standing
            if path is not None:
                base_matrix = self.world.compute_forward_kinematics_np(
                    root=self.world.root, tip=self.robot.root
                )
                velocity = path.compute_velocity(row=row, base_matrix=base_matrix)
            self.advance(
                simulation=simulation,
                row=row,
                velocity=velocity,
                seconds=step_count * step_size,
            )
        self.recorder.record(seconds=times[-1])
        simulation.stop_simulation()
        origin = replace(
            self.recording.origin,
            source=Path(__file__).name,
            undriven_joints=self.undriven_joints,
            is_pulled_onto_path=path is not None and self.base_gain > 0,
        )
        track = self.recorder.to_track(origin=origin)
        track.frames |= model_frames
        return track


# %% command line


def build_empty_scene() -> World:
    """
    :return: A world with nothing but a root to stand on.
    """
    world = World()
    with world.modify_world():
        world.add_kinematic_structure_entity(
            kinematic_structure_entity=Body(name=PrefixedName(name="floor"))
        )
    return world


def main() -> None:
    """
    Follow the recording and save what the simulated robot did.
    """
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("real", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--scene", type=Path)
    parser.add_argument("--objects", nargs="*", default=[], help="bodies to record")
    parser.add_argument("--rate", type=float, default=50, help="new targets per second")
    parser.add_argument("--from", dest="begin", type=float, default=0.0)
    parser.add_argument("--until", type=float, default=np.inf)
    parser.add_argument("--base-gain", type=float, default=2.0)
    arguments = parser.parse_args()
    real = RobotTrack.from_file(file=arguments.real)
    end = min(arguments.until, real.times[-1])
    recording = real.interpolate(
        times=np.arange(arguments.begin, end, 1 / arguments.rate)
    )
    if arguments.scene:
        world = runpy.run_path(str(arguments.scene))["build_scene"]()
    else:
        world = build_empty_scene()
    robot = RobotSpecification(semantic_annotation_type=HSRB).spawn(world=world)
    base_prefix = FrameOrigin.BASE.frame_key(frame="")
    robot_frames = [
        key.removeprefix(base_prefix)
        for key in real.frames
        if key.startswith(base_prefix)
    ]
    follower = RecordingFollower(
        recording=recording,
        world=world,
        robot=robot,
        base_gain=arguments.base_gain,
        recorder=TrackRecorder(
            world=world,
            robot=robot,
            robot_frames=robot_frames,
            objects=arguments.objects,
        ),
    )
    logger.info("Follows: %s", ", ".join(follower.targets))
    logger.info("No servo drives: %s", ", ".join(follower.undriven_joints))
    began = time.monotonic()
    follower.follow().save(file=arguments.out)
    logger.info(
        "%.1f s of the robot took %.0f s; saved %s",
        np.ptp(recording.times),
        time.monotonic() - began,
        arguments.out,
    )


if __name__ == "__main__":
    main()
