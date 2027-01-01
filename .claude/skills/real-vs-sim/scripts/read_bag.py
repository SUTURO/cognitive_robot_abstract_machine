#!/usr/bin/env python3
"""
Check a ROS 2 bag, and turn its joint states and transforms into a track::

    read_bag.py BAG [OUT.npz]

Without OUT it only reports what the bag holds and what it cannot answer. Times come from
the message headers; the times of reception are only checked.
"""

from __future__ import annotations

import argparse
import logging
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from enum import StrEnum
from pathlib import Path

import numpy as np
import rosbag2_py
from builtin_interfaces.msg import Time
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

from exceptions import NoJointStates
from poses import PoseSeries
from robot_track import FrameOrigin, RobotTrack, TrackOrigin

logger = logging.getLogger(__name__)

# %% names


class TopicEnding(StrEnum):
    """
    The endings of the topics the motion of a robot is read from.
    """

    JOINT_STATES = "joint_states"
    """
    The positions of the joints.
    """

    TRANSFORMS = "/tf"
    """
    The transforms that change.
    """

    STATIC_TRANSFORMS = "/tf_static"
    """
    The transforms that stay.
    """


class WorldFrame(StrEnum):
    """
    The frames the base may be given in, the best first.
    """

    MAP = "map"
    """
    The frame of the localization.
    """

    ODOMETRY = "odom"
    """
    The frame of the wheel odometry.
    """


@dataclass(kw_only=True)
class RecordingContent:
    """
    A kind of data that a comparison would profit from.
    """

    description: str
    """
    What it is.
    """

    words: tuple[str, ...]
    """
    Words of which one is in the name or type of every topic holding it.
    """

    consequence: str
    """
    What cannot be told without it.
    """

    def is_missing(self, *, topic_types: dict[str, str]) -> bool:
        """
        :param topic_types: The message type of each topic of a bag.
        :return: Whether no topic holds it.
        """
        text = " ".join([*topic_types, *topic_types.values()]).lower()
        return not any(word in text for word in self.words)


# %% transforms


@dataclass(kw_only=True)
class RecordedTransform:
    """
    The poses of a frame in its parent.
    """

    parent: str
    """
    The parent frame.
    """

    times: list[float] = field(default_factory=list)
    """
    When each pose was measured, in seconds.
    """

    poses: list[np.ndarray] = field(default_factory=list)
    """
    The poses, as in :attr:`PoseSeries.values`.
    """

    def interpolate(self, *, times: np.ndarray) -> PoseSeries:
        """
        :param times: The moments to know the pose at.
        """
        known_times, rows = np.unique(self.times, return_index=True)
        series = PoseSeries(values=np.array(self.poses)[rows])
        return series.interpolate(known_times=known_times, times=times)


@dataclass(kw_only=True)
class TransformTree:
    """
    The frames of a recording.
    """

    transforms: dict[str, RecordedTransform] = field(default_factory=dict)
    """
    The transform of each frame to its parent.
    """

    def add_message(self, *, message: TFMessage) -> None:
        """
        :param message: Transforms to add. A frame keeps its first parent.
        """
        for stamped in message.transforms:
            child = stamped.child_frame_id.lstrip("/")
            parent = stamped.header.frame_id.lstrip("/")
            known = self.transforms.setdefault(child, RecordedTransform(parent=parent))
            if known.parent != parent:
                continue
            position, rotation = (
                stamped.transform.translation,
                stamped.transform.rotation,
            )
            known.times.append(to_seconds(stamp=stamped.header.stamp))
            known.poses.append(
                np.array(
                    [
                        *(position.x, position.y, position.z),
                        *(rotation.x, rotation.y, rotation.z, rotation.w),
                    ]
                )
            )

    def list_ancestors(self, *, frame: str) -> list[str]:
        """
        :return: The frame itself and the frames above it, up to the root.
        """
        ancestors = [frame]
        while ancestors[-1] in self.transforms:
            ancestors.append(self.transforms[ancestors[-1]].parent)
        return ancestors

    def compute_poses(
        self, *, ancestor: str, frame: str, times: np.ndarray
    ) -> PoseSeries | None:
        """
        :return: The poses of the frame in the ancestor; none if it is not above it.
        """
        ancestors = self.list_ancestors(frame=frame)
        if ancestor not in ancestors:
            return None
        identity = np.array([0, 0, 0, 0, 0, 0, 1.0])
        poses = PoseSeries.from_constant(pose=identity, count=len(times))
        for link in ancestors[: ancestors.index(ancestor)]:
            poses = self.transforms[link].interpolate(times=times).chain(child=poses)
        return poses


# %% bags


def to_seconds(*, stamp: Time) -> float:
    """
    :param stamp: A time stamp of a message.
    :return: It in seconds.
    """
    return stamp.sec + stamp.nanosec * 1e-9


@dataclass(kw_only=True)
class RobotBag:
    """
    What a bag tells about the motion of a robot.
    """

    path: Path
    """
    The bag.
    """

    topic_types: dict[str, str] = field(default_factory=dict)
    """
    The message type of each topic.
    """

    joint_positions: dict[str, dict[float, float]] = field(
        default_factory=lambda: defaultdict(dict)
    )
    """
    The position of each joint by the time it was measured.
    """

    tree: TransformTree = field(default_factory=TransformTree)
    """
    The recorded frames.
    """

    reception_delays: list[float] = field(default_factory=list)
    """
    How long after its header's time each joint state was received, in seconds.
    """

    def read(self) -> None:
        """
        Read the bag. Fails if it holds no joint states.
        """
        reader = rosbag2_py.SequentialReader()
        reader.open(
            rosbag2_py.StorageOptions(uri=str(self.path), storage_id=""),
            rosbag2_py.ConverterOptions("cdr", "cdr"),
        )
        self.topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
        topics = [
            name for name in self.topic_types if name.endswith(tuple(TopicEnding))
        ]
        reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
        while topics and reader.has_next():
            topic, data, received_nanoseconds = reader.read_next()
            message = deserialize_message(data, get_message(self.topic_types[topic]))
            if topic.endswith(TopicEnding.JOINT_STATES):
                self.add_joint_state(
                    message=message, received=received_nanoseconds * 1e-9
                )
            else:
                self.tree.add_message(message=message)
        if not self.joint_positions:
            raise NoJointStates(bag=self.path)

    def add_joint_state(self, *, message: JointState, received: float) -> None:
        """
        :param message: The joint state to add.
        :param received: When it was received, in seconds.
        """
        measured = to_seconds(stamp=message.header.stamp)
        self.reception_delays.append(received - measured)
        for name, position in zip(message.name, message.position):
            self.joint_positions[name][measured] = position

    @property
    def measurement_times(self) -> np.ndarray:
        """
        When joint states were measured, in seconds of the robot's clock.
        """
        return np.array(
            sorted(
                {t for positions in self.joint_positions.values() for t in positions}
            )
        )

    def to_track(
        self, *, world_frame: str | None, frames: list[str], origin: TrackOrigin
    ) -> RobotTrack:
        """
        :param world_frame: The frame the base is given in; none if it is unknown.
        :param frames: The frames to record, seen from the base.
        :param origin: What the track says about itself.
        :return: The motion of the robot, starting at time zero.
        """
        times = self.measurement_times
        found = {
            FrameOrigin.BASE.frame_key(frame=frame): self.tree.compute_poses(
                ancestor=origin.base_frame, frame=frame, times=times
            )
            for frame in frames
        }
        if world_frame is not None:
            key = FrameOrigin.WORLD.frame_key(frame=origin.base_frame)
            found[key] = self.tree.compute_poses(
                ancestor=world_frame, frame=origin.base_frame, times=times
            )
        absent = [key for key, poses in found.items() if poses is None]
        if absent:
            logger.warning("Not in the transforms: %s", ", ".join(absent))
        joints = {}
        for name, positions in self.joint_positions.items():
            known_times = sorted(positions)
            values = [positions[t] for t in known_times]
            joints[name] = np.interp(times, known_times, values)
        return RobotTrack(
            times=times - times[0],
            joints=joints,
            frames={key: poses for key, poses in found.items() if poses is not None},
            origin=origin,
        )

    def find_world_frame(self, *, base_frame: str) -> str | None:
        """
        :return: The best frame the base is known in; none if there is none.
        """
        ancestors = self.tree.list_ancestors(frame=base_frame)
        return next((frame for frame in WorldFrame if frame in ancestors), None)

    # %% report

    def log_contents(self) -> None:
        """
        Report what the bag holds, and what cannot be told from it.
        """
        for name, message_type in sorted(self.topic_types.items()):
            logger.info("%s (%s)", name, message_type)
        times = self.measurement_times
        logger.info(
            "\n%s joints for %.1f s, measured %.0f times per second, longest gap %.2f s",
            len(self.joint_positions),
            np.ptp(times),
            1 / max(float(np.median(np.diff(times))), 1e-9),
            np.diff(times).max(),
        )
        delay = float(np.median(self.reception_delays))
        if abs(delay) > 1:
            logger.info(
                "The times of reception are %.0f s off; the headers' are used", delay
            )
        for content in (
            RecordingContent(
                description="commands",
                words=("trajectory", "cmd_vel", "command", "twist"),
                consequence="tracking error and intention can't be told apart",
            ),
            RecordingContent(
                description="forces",
                words=("wrench",),
                consequence="grip and contact can only be judged from pictures",
            ),
            RecordingContent(
                description="pictures",
                words=("image",),
                consequence="nothing shows where objects really were",
            ),
            RecordingContent(
                description="depth",
                words=("depth",),
                consequence="object positions can't be measured",
            ),
        ):
            if content.is_missing(topic_types=self.topic_types):
                logger.info("Missing %s: %s", content.description, content.consequence)

    def log_localization_jumps(self) -> None:
        """
        Report by how much the localization corrected itself at once.
        """
        odometry = self.tree.transforms.get(WorldFrame.ODOMETRY)
        if odometry is None or len(odometry.poses) < 2:
            return
        steps = np.diff(np.array(odometry.poses)[:, :2], axis=0)
        logger.info(
            "The localization corrects itself by up to %.0f mm at once; finer "
            "differences of the base in the map mean nothing",
            1000 * np.linalg.norm(steps, axis=1).max(),
        )


def log_motion(*, track: RobotTrack) -> None:
    """
    Report which joints move, and the events of a run.
    """
    moving = [
        f"{name} {np.ptp(positions):.2f}"
        for name, positions in track.joints.items()
        if np.ptp(positions) > 0.02
    ]
    logger.info("Joints that move: %s", ", ".join(moving))
    events = [f"{event.event} {event.seconds:.1f} s" for event in track.find_events()]
    logger.info("Events: %s", ", ".join(events))


# %% command line


def main() -> None:
    """
    Report on the bag, and save its track if asked to.
    """
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("bag", type=Path)
    parser.add_argument("out", type=Path, nargs="?")
    parser.add_argument("--world", help="the frame the base is given in")
    parser.add_argument("--base", default="base_footprint")
    parser.add_argument("--hand-joint", default="hand_motor_joint")
    parser.add_argument(
        "--frames",
        nargs="*",
        default=["hand_palm_link", "head_rgbd_sensor_link"],
        help="the frames to record, seen from the base",
    )
    arguments = parser.parse_args()
    bag = RobotBag(path=arguments.bag)
    bag.read()
    bag.log_contents()
    world_frame = arguments.world or bag.find_world_frame(base_frame=arguments.base)
    logger.info("Base given in: %s", world_frame)
    if world_frame == WorldFrame.MAP:
        bag.log_localization_jumps()
    track = bag.to_track(
        world_frame=world_frame,
        frames=arguments.frames,
        origin=TrackOrigin(
            source=str(arguments.bag),
            base_frame=arguments.base,
            hand_joint=arguments.hand_joint,
        ),
    )
    log_motion(track=track)
    if arguments.out:
        track.save(file=arguments.out)
        logger.info("Saved %s", arguments.out)


if __name__ == "__main__":
    main()
