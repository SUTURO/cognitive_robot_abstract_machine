"""
The keypoints of a T-shirt lying on a table, and how they are followed across the frames
of a query stream while the shirt is folded and moved around.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum

import numpy as np
import numpy.typing as npt

from robokudo.types.core import Annotation
from robokudo.types.cv import Point2D
from robokudo.types.laundry import DetectedClassName
from semantic_digital_twin.world_description.cloth import (
    TShirtKeypoint,
    TShirtKeypointPosition,
)

# %% the keypoints


class TShirtClassName(DetectedClassName):
    """
    The class names a T-shirt is detected by.
    """

    T_SHIRT = "t-shirt"
    """
    A T-shirt, however it lies or is folded.
    """


@dataclass(kw_only=True)
class DetectedTShirtKeypoint:
    """
    A keypoint of a T-shirt found in one color image.
    """

    pixel: Point2D
    """
    The color image pixel the keypoint was found at.
    """

    position: TShirtKeypointPosition
    """
    The keypoint, where it lies in the world and how sure the detector is of it.
    """


@dataclass(kw_only=True)
class TShirtKeypointAnnotation(Annotation):
    """
    The keypoints found on a T-shirt in one frame, in the order of
    :class:`TShirtKeypoint`, leaving out those the detector was not sure enough of.
    """

    keypoints: list[DetectedTShirtKeypoint] = field(default_factory=list)
    """
    The keypoints found, each at most once.
    """


class TShirtFoldState(StrEnum):
    """
    How far a T-shirt lying on a table has been folded.
    """

    FLAT = "flat"
    SLEEVES_FOLDED_IN = "sleeves_folded_in"
    FOLDED_IN_HALF = "folded_in_half"
    FOLDED = "folded"


class KeypointPositionSource(StrEnum):
    """
    How the current position of a tracked keypoint was obtained.
    """

    DETECTED = "detected"
    """
    The keypoint was detected in the latest frame.
    """

    HELD_BY_GRIPPER = "held_by_gripper"
    """
    The gripper holds the keypoint, which lies where the gripper is.
    """

    MOVED_WITH_SHIRT = "moved_with_shirt"
    """
    The keypoint is hidden and was carried along with the shirt's movement across the
    table since it was last detected or held.
    """

    LAST_KNOWN = "last_known"
    """
    The keypoint is hidden and lies where it was last detected or held.
    """


# %% what a frame shows


@dataclass(kw_only=True)
class KeypointDetection:
    """
    A keypoint detected in one frame, at its position on the table.
    """

    keypoint: TShirtKeypoint
    """
    The keypoint the detector identified.
    """

    position: npt.NDArray[np.float64]
    """
    The (x, y, z) position of the keypoint in the world frame, whose z-axis points up.
    """


@dataclass(kw_only=True)
class TShirtKeypointObservation:
    """
    What one frame shows of a T-shirt: the keypoints visible in it and the fold state
    the detector takes the shirt to be in.
    """

    detections: list[KeypointDetection] = field(default_factory=list)
    """
    The visible keypoints, each at most once.
    """

    fold_state: TShirtFoldState | None = None
    """
    The fold state the detector sees, ``None`` if it reports none.
    """


@dataclass(kw_only=True)
class HeldKeypoint:
    """
    The keypoint the robot's gripper holds, and where the gripper holds it.
    """

    keypoint: TShirtKeypoint
    """
    The keypoint in the gripper.
    """

    position: npt.NDArray[np.float64]
    """
    The (x, y, z) position of the point between the gripper's fingers in the world
    frame.
    """


# %% the shirt's movement across the table


@dataclass(kw_only=True)
class KeypointDisplacement:
    """
    Where a keypoint seen in two consecutive frames lay in the first and lies in the
    second.
    """

    before: npt.NDArray[np.float64]
    """
    The (x, y, z) world position in the earlier frame.
    """

    after: npt.NDArray[np.float64]
    """
    The (x, y, z) world position in the later frame.
    """


@dataclass(kw_only=True)
class RigidMotionOnTable:
    """
    A movement of a shirt across a horizontal table that keeps its shape: a turn about
    the vertical axis followed by a horizontal shift.
    """

    rotation: npt.NDArray[np.float64]
    """
    The 2x2 rotation of the horizontal (x, y) coordinates.
    """

    translation: npt.NDArray[np.float64]
    """
    The horizontal (x, y) shift applied after the rotation, in metres.
    """

    @classmethod
    def from_displacements(
        cls, *, displacements: list[KeypointDisplacement]
    ) -> RigidMotionOnTable:
        """
        :param displacements: At least one displacement of a keypoint that moved with
            the shirt.
        :return: The motion that best explains the displacements in the least-squares
            sense; a pure shift for a single displacement.
        """
        before = np.array([displacement.before[:2] for displacement in displacements])
        after = np.array([displacement.after[:2] for displacement in displacements])
        before_centroid = before.mean(axis=0)
        after_centroid = after.mean(axis=0)
        rotation = np.eye(2)
        if len(displacements) > 1:
            covariance = (before - before_centroid).T @ (after - after_centroid)
            u, _, vt = np.linalg.svd(covariance)
            reflection_fix = np.diag([1.0, np.sign(np.linalg.det(vt.T @ u.T))])
            rotation = vt.T @ reflection_fix @ u.T
        return cls(
            rotation=rotation, translation=after_centroid - rotation @ before_centroid
        )

    def move(self, *, position: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
        """
        :param position: An (x, y, z) world position on the shirt.
        :return: Where the position lies after the motion, at the same height.
        """
        moved = position.copy()
        moved[:2] = self.rotation @ position[:2] + self.translation
        return moved


# %% following the keypoints across frames


@dataclass(kw_only=True)
class FollowedDetections:
    """
    What one frame's detections did to the tracks of their keypoints.
    """

    accepted_keypoints: set[TShirtKeypoint] = field(default_factory=set)
    """
    The keypoints whose tracks a detection started, updated or moved.
    """

    displacements: list[KeypointDisplacement] = field(default_factory=list)
    """
    How the keypoints whose tracks a nearby detection updated moved, which shows how
    the shirt moved.
    """


@dataclass(kw_only=True)
class TrackedKeypoint:
    """
    Where a keypoint is believed to lie, and how that was found out.
    """

    keypoint: TShirtKeypoint
    """
    The keypoint.
    """

    position: npt.NDArray[np.float64]
    """
    The (x, y, z) position of the keypoint in the world frame.
    """

    source: KeypointPositionSource
    """
    How :attr:`position` was obtained.
    """


@dataclass(kw_only=True)
class KeypointTrack:
    """
    A keypoint followed across frames, with the detections that disagree with it.
    """

    tracked: TrackedKeypoint
    """
    Where the keypoint is believed to lie.
    """

    candidate_positions: list[npt.NDArray[np.float64]] = field(default_factory=list)
    """
    The detections in a row, oldest first, at one spot too far from :attr:`tracked` to
    be accepted yet.
    """


@dataclass(kw_only=True)
class TrackedTShirtKeypoints:
    """
    The keypoints of a T-shirt followed across the frames of a query stream, while the
    shirt is folded and moved across the table, including those hidden from the camera.
    """

    maximum_jump: float = 0.05
    """
    How far, in metres, a detection may lie from the tracked position of its keypoint
    to be accepted at once.
    """

    smoothing: float = 0.5
    """
    The weight, between 0 and 1, an accepted detection has against the tracked position
    it updates; 1 takes the detection as it is.
    """

    confirmation_frames: int = 3
    """
    For how many frames in a row a detection has to stay at a spot too far from its
    keypoint, or the detector has to see an unexpected fold state, before it counts.
    """

    tracks: dict[TShirtKeypoint, KeypointTrack] = field(default_factory=dict)
    """
    The keypoints followed so far.
    """

    fold_state_mismatch_frames: int = 0
    """
    For how many frames in a row the detector saw a fold state other than the expected
    one.
    """

    @property
    def keypoints(self) -> list[TrackedKeypoint]:
        """
        Every keypoint followed so far, in the order of :class:`TShirtKeypoint`.
        """
        return [
            self.tracks[keypoint].tracked
            for keypoint in TShirtKeypoint
            if keypoint in self.tracks
        ]

    @property
    def fold_state_mismatch(self) -> bool:
        """
        Whether the detector has seen a fold state other than the expected one for
        :attr:`confirmation_frames` frames in a row, as after a fold that failed.
        """
        return self.fold_state_mismatch_frames >= self.confirmation_frames

    def follow(
        self,
        *,
        observation: TShirtKeypointObservation,
        expected_fold_state: TShirtFoldState,
        held_keypoint: HeldKeypoint | None = None,
    ) -> None:
        """
        Take a frame into account.

        :param observation: What the frame shows of the shirt.
        :param expected_fold_state: The fold state the robot's last fold should have
            left the shirt in.
        :param held_keypoint: The keypoint the gripper holds, ``None`` if it holds none.
        """
        detections = [
            detection
            for detection in self.detections_on_the_tracked_sides(
                detections=observation.detections
            )
            if held_keypoint is None or detection.keypoint != held_keypoint.keypoint
        ]
        followed = self.follow_detections(detections=detections)
        hidden = set(self.tracks) - followed.accepted_keypoints
        if held_keypoint is not None:
            hidden.discard(held_keypoint.keypoint)
        self.follow_hidden_keypoints(
            keypoints=hidden,
            detected_keypoints={detection.keypoint for detection in detections},
            displacements=followed.displacements,
        )
        if held_keypoint is not None:
            self.tracks[held_keypoint.keypoint] = KeypointTrack(
                tracked=TrackedKeypoint(
                    keypoint=held_keypoint.keypoint,
                    position=held_keypoint.position,
                    source=KeypointPositionSource.HELD_BY_GRIPPER,
                )
            )
        self.follow_fold_state(
            seen=observation.fold_state, expected=expected_fold_state
        )

    def detections_on_the_tracked_sides(
        self, *, detections: list[KeypointDetection]
    ) -> list[KeypointDetection]:
        """
        :param detections: The keypoints detected in a frame.
        :return: The detections, with left and right swapped if the detector took the
            shirt for its mirror image, judged by which lies closer to the tracked
            keypoints.
        """
        comparable = [
            detection
            for detection in detections
            if detection.keypoint in self.tracks
            and detection.keypoint.mirrored in self.tracks
        ]
        distance_as_detected = sum(
            self.distance_to_track(
                keypoint=detection.keypoint, position=detection.position
            )
            for detection in comparable
        )
        distance_mirrored = sum(
            self.distance_to_track(
                keypoint=detection.keypoint.mirrored, position=detection.position
            )
            for detection in comparable
        )
        if distance_mirrored >= distance_as_detected:
            return detections
        return [
            KeypointDetection(
                keypoint=detection.keypoint.mirrored, position=detection.position
            )
            for detection in detections
        ]

    def distance_to_track(
        self, *, keypoint: TShirtKeypoint, position: npt.NDArray[np.float64]
    ) -> float:
        """
        :param keypoint: A keypoint followed so far.
        :param position: A world position.
        :return: The distance from the position to the keypoint's tracked position, in
            metres.
        """
        return float(np.linalg.norm(position - self.tracks[keypoint].tracked.position))

    def follow_detections(
        self, *, detections: list[KeypointDetection]
    ) -> FollowedDetections:
        """
        Start, update or keep the track of each detected keypoint.

        :param detections: The detected keypoints, on the tracked sides.
        :return: Which detections were accepted, and how the keypoints whose tracks
            they updated moved.
        """
        followed = FollowedDetections()
        for detection in detections:
            track = self.tracks.get(detection.keypoint)
            if track is None:
                self.tracks[detection.keypoint] = self.detected_track(
                    detection=detection
                )
                followed.accepted_keypoints.add(detection.keypoint)
                continue
            if (
                self.distance_to_track(
                    keypoint=detection.keypoint, position=detection.position
                )
                <= self.maximum_jump
            ):
                before = track.tracked.position
                after = before + self.smoothing * (detection.position - before)
                self.tracks[detection.keypoint] = self.detected_track(
                    detection=KeypointDetection(
                        keypoint=detection.keypoint, position=after
                    )
                )
                followed.accepted_keypoints.add(detection.keypoint)
                followed.displacements.append(
                    KeypointDisplacement(before=before, after=after)
                )
                continue
            if self.collect_candidate(track=track, position=detection.position):
                followed.accepted_keypoints.add(detection.keypoint)
        return followed

    @staticmethod
    def detected_track(*, detection: KeypointDetection) -> KeypointTrack:
        """
        :param detection: A keypoint at the position it is now believed to lie at.
        :return: A track of the keypoint at that position, detected in this frame.
        """
        return KeypointTrack(
            tracked=TrackedKeypoint(
                keypoint=detection.keypoint,
                position=detection.position,
                source=KeypointPositionSource.DETECTED,
            )
        )

    def collect_candidate(
        self, *, track: KeypointTrack, position: npt.NDArray[np.float64]
    ) -> bool:
        """
        Note a detection too far from its keypoint's track, moving the track there once
        the detections stayed at that spot for :attr:`confirmation_frames` frames.

        :param track: The track of the detected keypoint.
        :param position: The detected world position.
        :return: Whether the track was moved to the detection.
        """
        candidates = track.candidate_positions
        if (
            len(candidates) > 0
            and np.linalg.norm(position - candidates[-1]) > self.maximum_jump
        ):
            candidates = []
        candidates = [*candidates, position]
        if len(candidates) < self.confirmation_frames:
            track.candidate_positions = candidates
            return False
        self.tracks[track.tracked.keypoint] = self.detected_track(
            detection=KeypointDetection(
                keypoint=track.tracked.keypoint, position=position
            )
        )
        return True

    def follow_hidden_keypoints(
        self,
        *,
        keypoints: set[TShirtKeypoint],
        detected_keypoints: set[TShirtKeypoint],
        displacements: list[KeypointDisplacement],
    ) -> None:
        """
        Carry the keypoints hidden in this frame along with the shirt's movement, if the
        accepted detections show one, and forget the candidates of undetected ones.

        :param keypoints: The tracked keypoints without an accepted detection in this
            frame, apart from the one the gripper holds.
        :param detected_keypoints: The keypoints detected in this frame.
        :param displacements: The displacements of the accepted detections.
        """
        motion = (
            RigidMotionOnTable.from_displacements(displacements=displacements)
            if len(displacements) > 0
            else None
        )
        for keypoint in keypoints:
            track = self.tracks[keypoint]
            if keypoint not in detected_keypoints:
                track.candidate_positions = []
            if motion is not None:
                track.tracked = TrackedKeypoint(
                    keypoint=keypoint,
                    position=motion.move(position=track.tracked.position),
                    source=KeypointPositionSource.MOVED_WITH_SHIRT,
                )
                continue
            if track.tracked.source in (
                KeypointPositionSource.DETECTED,
                KeypointPositionSource.HELD_BY_GRIPPER,
            ):
                track.tracked = TrackedKeypoint(
                    keypoint=keypoint,
                    position=track.tracked.position,
                    source=KeypointPositionSource.LAST_KNOWN,
                )

    def follow_fold_state(
        self, *, seen: TShirtFoldState | None, expected: TShirtFoldState
    ) -> None:
        """
        Count the frames in a row in which the detector saw an unexpected fold state.

        :param seen: The fold state the detector saw, ``None`` if it reported none,
            which leaves the count as it is.
        :param expected: The fold state the shirt should be in.
        """
        if seen is None:
            return
        if seen == expected:
            self.fold_state_mismatch_frames = 0
            return
        self.fold_state_mismatch_frames += 1
