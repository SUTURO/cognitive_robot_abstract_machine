"""
Tests for following the keypoints of a T-shirt on a table across frames while it is
folded and moved: smoothing, rejecting and confirming jumps, carrying hidden keypoints
along, the gripper's keypoint, mirrored detections and failed folds.
"""

from __future__ import annotations

import numpy as np
import numpy.typing as npt
import pytest

from robokudo.types.tshirt_keypoints import (
    HeldKeypoint,
    KeypointDetection,
    KeypointPositionSource,
    RigidMotionOnTable,
    TrackedTShirtKeypoints,
    TShirtFoldState,
    TShirtKeypointObservation,
)
from semantic_digital_twin.world_description.cloth import TShirtKeypoint

# %% fixtures


@pytest.fixture
def flat_shirt() -> dict[TShirtKeypoint, npt.NDArray[np.float64]]:
    """
    :return: The world position of every keypoint of a flat T-shirt lying face up on a
        table at height 0.75 m, its neck pointing along y.
    """
    table_height = 0.75
    layout = {
        TShirtKeypoint.SHOULDER_LEFT: (-0.18, 0.30),
        TShirtKeypoint.NECK_LEFT: (-0.07, 0.33),
        TShirtKeypoint.NECK_RIGHT: (0.07, 0.33),
        TShirtKeypoint.SHOULDER_RIGHT: (0.18, 0.30),
        TShirtKeypoint.SLEEVE_RIGHT_TOP: (0.33, 0.20),
        TShirtKeypoint.SLEEVE_RIGHT_BOTTOM: (0.27, 0.10),
        TShirtKeypoint.ARMPIT_RIGHT: (0.20, 0.14),
        TShirtKeypoint.WAIST_RIGHT: (0.20, -0.30),
        TShirtKeypoint.WAIST_LEFT: (-0.20, -0.30),
        TShirtKeypoint.ARMPIT_LEFT: (-0.20, 0.14),
        TShirtKeypoint.SLEEVE_LEFT_BOTTOM: (-0.27, 0.10),
        TShirtKeypoint.SLEEVE_LEFT_TOP: (-0.33, 0.20),
    }
    return {
        keypoint: np.array([x, y, table_height]) for keypoint, (x, y) in layout.items()
    }


@pytest.fixture
def tracker(
    flat_shirt: dict[TShirtKeypoint, npt.NDArray[np.float64]],
) -> TrackedTShirtKeypoints:
    """
    :return: A tracker that has seen every keypoint of the flat shirt once.
    """
    tracker = TrackedTShirtKeypoints()
    tracker.follow(
        observation=observation_of(positions=flat_shirt),
        expected_fold_state=TShirtFoldState.FLAT,
    )
    return tracker


def observation_of(
    *,
    positions: dict[TShirtKeypoint, npt.NDArray[np.float64]],
    fold_state: TShirtFoldState | None = None,
) -> TShirtKeypointObservation:
    """
    :return: A frame in which exactly the given keypoints are detected where given.
    """
    return TShirtKeypointObservation(
        detections=[
            KeypointDetection(keypoint=keypoint, position=position)
            for keypoint, position in positions.items()
        ],
        fold_state=fold_state,
    )


def tracked(
    tracker: TrackedTShirtKeypoints, keypoint: TShirtKeypoint
) -> tuple[npt.NDArray[np.float64], KeypointPositionSource]:
    """
    :return: The tracked position of the keypoint and how it was obtained.
    """
    track = tracker.tracks[keypoint].tracked
    return track.position, track.source


# %% the keypoints


def test_a_keypoint_mirrored_is_the_same_point_on_the_other_side() -> None:
    """
    Mirroring swaps left and right and leaves the rest of the point's identity alone.
    """
    assert TShirtKeypoint.SLEEVE_LEFT_TOP.mirrored == TShirtKeypoint.SLEEVE_RIGHT_TOP
    assert all(keypoint.mirrored.mirrored == keypoint for keypoint in TShirtKeypoint)


# %% detected keypoints


def test_the_first_frame_places_every_keypoint_where_it_was_detected(
    tracker: TrackedTShirtKeypoints,
    flat_shirt: dict[TShirtKeypoint, npt.NDArray[np.float64]],
) -> None:
    """
    Without a track to compare with, each detection is taken as it is.
    """
    assert [keypoint.keypoint for keypoint in tracker.keypoints] == list(TShirtKeypoint)
    for keypoint in tracker.keypoints:
        assert np.array_equal(keypoint.position, flat_shirt[keypoint.keypoint])
        assert keypoint.source == KeypointPositionSource.DETECTED


def test_a_nearby_detection_moves_the_keypoint_part_of_the_way(
    tracker: TrackedTShirtKeypoints,
    flat_shirt: dict[TShirtKeypoint, npt.NDArray[np.float64]],
) -> None:
    """
    A detection within the jump limit is blended into the tracked position.
    """
    neck = TShirtKeypoint.NECK_LEFT
    detected = flat_shirt[neck] + np.array([0.02, 0.0, 0.0])

    tracker.follow(
        observation=observation_of(positions={neck: detected}),
        expected_fold_state=TShirtFoldState.FLAT,
    )

    position, source = tracked(tracker, neck)
    expected = flat_shirt[neck] + tracker.smoothing * (detected - flat_shirt[neck])
    assert np.allclose(position, expected)
    assert source == KeypointPositionSource.DETECTED


def test_a_jump_counts_only_once_it_stays_for_the_confirmation_frames(
    tracker: TrackedTShirtKeypoints,
    flat_shirt: dict[TShirtKeypoint, npt.NDArray[np.float64]],
) -> None:
    """
    A detection far from its keypoint is ignored until it stays at the new spot for
    :attr:`TrackedTShirtKeypoints.confirmation_frames` frames in a row.
    """
    sleeve = TShirtKeypoint.SLEEVE_LEFT_TOP
    jumped = flat_shirt[sleeve] + np.array([0.0, -0.3, 0.0])
    sources = []

    for _ in range(tracker.confirmation_frames):
        tracker.follow(
            observation=observation_of(positions={sleeve: jumped}),
            expected_fold_state=TShirtFoldState.FLAT,
        )
        sources.append(tracked(tracker, sleeve)[1])

    position, _ = tracked(tracker, sleeve)
    assert sources == [KeypointPositionSource.LAST_KNOWN] * (
        tracker.confirmation_frames - 1
    ) + [KeypointPositionSource.DETECTED]
    assert np.array_equal(position, jumped)


# %% hidden keypoints


def test_a_hidden_keypoint_moves_with_the_shirt_the_others_show_sliding(
    flat_shirt: dict[TShirtKeypoint, npt.NDArray[np.float64]],
) -> None:
    """
    When the visible keypoints turn and shift together, a hidden keypoint is carried
    along by the same motion.
    """
    tracker = TrackedTShirtKeypoints(smoothing=1.0)
    tracker.follow(
        observation=observation_of(positions=flat_shirt),
        expected_fold_state=TShirtFoldState.FLAT,
    )
    angle = 0.05
    motion = RigidMotionOnTable(
        rotation=np.array(
            [[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]]
        ),
        translation=np.array([0.02, 0.01]),
    )
    hidden = TShirtKeypoint.SLEEVE_RIGHT_TOP
    moved_shirt = {
        keypoint: motion.move(position=position)
        for keypoint, position in flat_shirt.items()
        if keypoint != hidden
    }

    tracker.follow(
        observation=observation_of(positions=moved_shirt),
        expected_fold_state=TShirtFoldState.FLAT,
    )

    position, source = tracked(tracker, hidden)
    assert np.allclose(position, motion.move(position=flat_shirt[hidden]))
    assert source == KeypointPositionSource.MOVED_WITH_SHIRT


def test_a_hidden_keypoint_stays_where_it_was_last_seen_when_nothing_moves(
    tracker: TrackedTShirtKeypoints,
    flat_shirt: dict[TShirtKeypoint, npt.NDArray[np.float64]],
) -> None:
    """
    Without accepted detections there is no motion to carry a hidden keypoint along.
    """
    tracker.follow(
        observation=TShirtKeypointObservation(),
        expected_fold_state=TShirtFoldState.FLAT,
    )

    position, source = tracked(tracker, TShirtKeypoint.WAIST_LEFT)
    assert np.array_equal(position, flat_shirt[TShirtKeypoint.WAIST_LEFT])
    assert source == KeypointPositionSource.LAST_KNOWN


# %% the gripper's keypoint


def test_the_held_keypoint_lies_where_the_gripper_is_whatever_is_detected(
    tracker: TrackedTShirtKeypoints,
    flat_shirt: dict[TShirtKeypoint, npt.NDArray[np.float64]],
) -> None:
    """
    The gripper's position is exact while the arm may hide the keypoint or a detection
    of it is wrong.
    """
    sleeve = TShirtKeypoint.SLEEVE_LEFT_BOTTOM
    gripper = np.array([0.0, 0.1, 0.9])

    tracker.follow(
        observation=observation_of(positions={sleeve: flat_shirt[sleeve]}),
        expected_fold_state=TShirtFoldState.FLAT,
        held_keypoint=HeldKeypoint(keypoint=sleeve, position=gripper),
    )

    position, source = tracked(tracker, sleeve)
    assert np.array_equal(position, gripper)
    assert source == KeypointPositionSource.HELD_BY_GRIPPER


# %% mirrored detections


def test_a_shirt_detected_as_its_mirror_image_keeps_its_sides(
    tracker: TrackedTShirtKeypoints,
    flat_shirt: dict[TShirtKeypoint, npt.NDArray[np.float64]],
) -> None:
    """
    Detections whose left and right are swapped are swapped back, judged by the tracked
    keypoints, instead of being rejected as jumps.
    """
    mirrored = {
        keypoint.mirrored: position for keypoint, position in flat_shirt.items()
    }

    tracker.follow(
        observation=observation_of(positions=mirrored),
        expected_fold_state=TShirtFoldState.FLAT,
    )

    for keypoint in tracker.keypoints:
        assert np.allclose(keypoint.position, flat_shirt[keypoint.keypoint])
        assert keypoint.source == KeypointPositionSource.DETECTED


# %% failed folds


def test_an_unexpected_fold_state_counts_once_it_stays_for_the_confirmation_frames(
    tracker: TrackedTShirtKeypoints,
) -> None:
    """
    A fold that failed shows as the detector seeing another fold state than the expected
    one, frame after frame; a single frame does not count.
    """
    mismatches = []

    for _ in range(tracker.confirmation_frames):
        tracker.follow(
            observation=TShirtKeypointObservation(fold_state=TShirtFoldState.FLAT),
            expected_fold_state=TShirtFoldState.SLEEVES_FOLDED_IN,
        )
        mismatches.append(tracker.fold_state_mismatch)

    assert mismatches == [False] * (tracker.confirmation_frames - 1) + [True]


def test_seeing_the_expected_fold_state_clears_the_mismatch(
    tracker: TrackedTShirtKeypoints,
) -> None:
    """
    Once the detector sees the expected fold state, earlier mismatches no longer count.
    """
    for _ in range(tracker.confirmation_frames):
        tracker.follow(
            observation=TShirtKeypointObservation(fold_state=TShirtFoldState.FLAT),
            expected_fold_state=TShirtFoldState.SLEEVES_FOLDED_IN,
        )

    tracker.follow(
        observation=TShirtKeypointObservation(
            fold_state=TShirtFoldState.SLEEVES_FOLDED_IN
        ),
        expected_fold_state=TShirtFoldState.SLEEVES_FOLDED_IN,
    )

    assert not tracker.fold_state_mismatch
