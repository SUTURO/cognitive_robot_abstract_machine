"""
Writing down what a simulated robot and the objects around it do.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from poses import PoseSeries
from robot_track import FrameOrigin, RobotTrack, TrackOrigin
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import ActiveConnection1DOF
from semantic_digital_twin.world_description.world_entity import (
    KinematicStructureEntity,
)


@dataclass(kw_only=True)
class ObservedPose:
    """
    A frame whose pose in another one is recorded.
    """

    root: KinematicStructureEntity
    """
    The frame the pose is given in.
    """

    tip: KinematicStructureEntity
    """
    The frame that is observed.
    """


@dataclass(kw_only=True)
class TrackRecorder:
    """
    Records the joints of a robot and the poses of frames and objects in a world.
    """

    world: World
    """
    The world the physics is copied into.
    """

    robot: AbstractRobot
    """
    The robot.
    """

    robot_frames: list[str]
    """
    The frames of the robot to record, seen from its base; those it lacks are left out.
    """

    objects: list[str]
    """
    The bodies to record in the world.
    """

    times: list[float] = field(default_factory=list)
    """
    The recorded moments in seconds.
    """

    joint_positions: dict[str, list[float]] = field(default_factory=dict)
    """
    The positions of each joint at these moments, in radians or metres.
    """

    matrices: dict[str, list[np.ndarray]] = field(default_factory=dict)
    """
    The transformations of each recorded frame at these moments, by its key in the
    track.
    """

    connections: dict[str, ActiveConnection1DOF] = field(init=False)
    """
    The joints of the robot by name.
    """

    observed_poses: dict[str, ObservedPose] = field(init=False)
    """
    What is recorded, by its key in the track.
    """

    def __post_init__(self) -> None:
        """
        Look up the joints and frames to record.
        """
        self.connections = {
            connection.name.name: connection
            for connection in self.robot.connections
            if isinstance(connection, ActiveConnection1DOF)
        }
        base = self.robot.root
        world_root = self.world.root
        self.observed_poses = {
            FrameOrigin.WORLD.frame_key(frame=base.name.name): ObservedPose(
                root=world_root, tip=base
            )
        }
        for entity in self.world.kinematic_structure_entities:
            if entity.name.name in self.robot_frames:
                key = FrameOrigin.BASE.frame_key(frame=entity.name.name)
                self.observed_poses[key] = ObservedPose(root=base, tip=entity)
        for name in self.objects:
            self.observed_poses[FrameOrigin.WORLD.frame_key(frame=name)] = ObservedPose(
                root=world_root, tip=self.world.get_body_by_name(name=name)
            )

    def record(self, *, seconds: float) -> None:
        """
        Write down the current state of the world.

        :param seconds: The time to write it down for.
        """
        self.times.append(seconds)
        for name, connection in self.connections.items():
            position = self.world.state[connection.raw_dof.id].position
            self.joint_positions.setdefault(name, []).append(position)
        for key, observed in self.observed_poses.items():
            matrix = self.world.compute_forward_kinematics_np(
                root=observed.root, tip=observed.tip
            )
            self.matrices.setdefault(key, []).append(np.array(matrix))

    def to_track(self, *, origin: TrackOrigin) -> RobotTrack:
        """
        :param origin: What the track says about itself.
        :return: Everything recorded so far.
        """
        return RobotTrack(
            times=np.array(self.times),
            joints={n: np.array(p) for n, p in self.joint_positions.items()},
            frames={
                k: PoseSeries.from_matrices(matrices=m)
                for k, m in self.matrices.items()
            },
            origin=origin,
        )
