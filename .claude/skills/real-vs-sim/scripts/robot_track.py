"""
What a robot did over time, in the same form for a bag and a simulation.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from enum import StrEnum
from pathlib import Path

import numpy as np
from typing_extensions import Self

from krrood.adapters.json_serializer import from_json, to_json
from poses import PoseSeries

# %% names


class FrameOrigin(StrEnum):
    """
    What a recorded frame is seen from.
    """

    WORLD = "world"
    """
    The fixed frame of the run.
    """

    BASE = "base"
    """
    The base of the robot.
    """

    MODEL = "model"
    """
    The base of the robot model, when its joints are set to the recorded positions.
    """

    def frame_key(self, *, frame: str) -> str:
        """
        :param frame: The name of the frame.
        :return: The key of its poses in a track.
        """
        return f"{self}>{frame}"


class RunEvent(StrEnum):
    """
    Something that happens in a run and shows in the motion of the robot.
    """

    HAND_OPENS = "hand opens"
    """
    The hand passes from closed to open.
    """

    HAND_CLOSES = "hand closes"
    """
    The hand passes from open to closed.
    """

    BASE_STARTS = "base starts"
    """
    The base begins to drive.
    """

    BASE_STOPS = "base stops"
    """
    The base comes to rest.
    """


class ArchivePrefix(StrEnum):
    """
    The beginnings of the array names in a saved track.
    """

    JOINT = "joint:"
    """
    The positions of a joint.
    """

    FRAME = "frame:"
    """
    The poses of a frame.
    """

    TIMES = "times"
    """
    The moments; the whole name.
    """

    ORIGIN = "origin"
    """
    Where the track comes from, as JSON; the whole name.
    """


# %% tracks


@dataclass(kw_only=True)
class EventTime:
    """
    An event and when it happened.
    """

    event: RunEvent
    """
    What happened.
    """

    seconds: float
    """
    When, since the start of the run.
    """


@dataclass(kw_only=True)
class TrackOrigin:
    """
    Where a track comes from, and what of the robot it describes.
    """

    source: str
    """
    The bag or program the track was made from.
    """

    base_frame: str = "base_footprint"
    """
    The frame of the robot's base.
    """

    hand_joint: str = "hand_motor_joint"
    """
    The joint that opens and closes the hand.
    """

    undriven_joints: list[str] = field(default_factory=list)
    """
    The joints nothing drove, whose positions therefore say nothing.
    """

    is_pulled_onto_path: bool = False
    """
    Whether the base was corrected towards a recorded path.
    """


@dataclass(kw_only=True)
class RobotTrack:
    """
    The joints and frames of a robot over time.
    """

    times: np.ndarray
    """
    Seconds since the start of the run, rising.
    """

    joints: dict[str, np.ndarray]
    """
    The position of each joint at these times, in radians or metres.
    """

    frames: dict[str, PoseSeries]
    """
    The poses at these times by :meth:`FrameOrigin.frame_key`.
    """

    origin: TrackOrigin
    """
    Where the track comes from.
    """

    # %% files

    def save(self, *, file: Path) -> None:
        """
        :param file: The ``.npz`` file to write.
        """
        np.savez_compressed(
            file,
            **{
                ArchivePrefix.TIMES.value: self.times,
                ArchivePrefix.ORIGIN.value: json.dumps(to_json(self.origin)),
            },
            **{f"{ArchivePrefix.JOINT}{n}": v for n, v in self.joints.items()},
            **{f"{ArchivePrefix.FRAME}{n}": p.values for n, p in self.frames.items()},
        )

    @classmethod
    def from_file(cls, *, file: Path) -> Self:
        """
        :param file: A file :meth:`save` wrote.
        """
        arrays = np.load(file)
        return cls(
            times=arrays[ArchivePrefix.TIMES],
            joints={
                name.removeprefix(ArchivePrefix.JOINT): arrays[name]
                for name in arrays.files
                if name.startswith(ArchivePrefix.JOINT)
            },
            frames={
                name.removeprefix(ArchivePrefix.FRAME): PoseSeries(values=arrays[name])
                for name in arrays.files
                if name.startswith(ArchivePrefix.FRAME)
            },
            origin=from_json(json.loads(str(arrays[ArchivePrefix.ORIGIN]))),
        )

    # %% reading

    @property
    def base_poses(self) -> PoseSeries | None:
        """
        The poses of the base in the world; none if they are unknown.
        """
        return self.frames.get(
            FrameOrigin.WORLD.frame_key(frame=self.origin.base_frame)
        )

    def interpolate(self, *, times: np.ndarray) -> RobotTrack:
        """
        :param times: Other moments of the run.
        :return: The track at those moments.
        """
        return RobotTrack(
            times=times,
            joints={n: np.interp(times, self.times, v) for n, v in self.joints.items()},
            frames={
                name: poses.interpolate(known_times=self.times, times=times)
                for name, poses in self.frames.items()
            },
            origin=self.origin,
        )

    # %% events

    def find_events(
        self,
        *,
        open_hand_position: float = 0.5,
        driving_speed: float = 0.03,
        sampling_period: float = 0.05,
    ) -> list[EventTime]:
        """
        :param open_hand_position: The position of the hand's joint from which it counts
            as open.
        :param driving_speed: The speed in m/s from which the base counts as driving.
        :param sampling_period: How finely the run is searched, in seconds.
        :return: The events of the run in their order.
        """
        times = np.arange(self.times[0], self.times[-1], sampling_period)
        track = self.interpolate(times=times)
        events = []
        if self.origin.hand_joint in track.joints:
            events += StateChanges(
                times=times,
                is_on=track.joints[self.origin.hand_joint] > open_hand_position,
                switched_on=RunEvent.HAND_OPENS,
                switched_off=RunEvent.HAND_CLOSES,
            ).find_events()
        if track.base_poses is not None:
            velocities = np.gradient(track.base_poses.positions[:, :2], times, axis=0)
            speeds = np.linalg.norm(velocities, axis=1)
            window = np.ones(10) / 10
            events += StateChanges(
                times=times,
                is_on=np.convolve(speeds, window, mode="same") > driving_speed,
                switched_on=RunEvent.BASE_STARTS,
                switched_off=RunEvent.BASE_STOPS,
            ).find_events()
        return sorted(events, key=lambda event: event.seconds)


@dataclass(kw_only=True)
class StateChanges:
    """
    A state that is on or off at each moment, and the events its changes mean.
    """

    times: np.ndarray
    """
    The moments in seconds.
    """

    is_on: np.ndarray
    """
    The state at each moment.
    """

    switched_on: RunEvent
    """
    What it means when the state goes on.
    """

    switched_off: RunEvent
    """
    What it means when the state goes off.
    """

    shortest_duration: float = 0.5
    """
    The time in seconds a state has to last to count.
    """

    def find_events(self) -> list[EventTime]:
        """
        :return: The changes of the state in their order.
        """
        borders = np.flatnonzero(np.diff(self.is_on.astype(int))) + 1
        events = []
        last_state = None
        for begin, end in zip([0, *borders], [*borders, len(self.is_on)]):
            state = bool(self.is_on[begin])
            duration = self.times[end - 1] - self.times[begin]
            if last_state is None:
                last_state = state
                continue
            if state == last_state or duration < self.shortest_duration:
                continue
            last_state = state
            event = self.switched_on if state else self.switched_off
            events.append(EventTime(event=event, seconds=float(self.times[begin])))
        return events
