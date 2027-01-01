"""
Tests for comparing a real run with a simulated one.
"""

from __future__ import annotations

import importlib
from collections.abc import Iterator
from pathlib import Path
from types import ModuleType

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from .conftest import SkillFolder, import_script

# %% a run


@pytest.fixture
def compare_tracks() -> Iterator[ModuleType]:
    """
    The script.
    """
    skill = SkillFolder.REAL_VS_SIM
    with import_script(skill=skill, module_name="compare_tracks") as module:
        yield module


@pytest.fixture
def robot_track(compare_tracks: ModuleType) -> ModuleType:
    """
    The module of the tracks, as the script imports it.
    """
    return importlib.import_module("robot_track")


@pytest.fixture
def track(robot_track: ModuleType):
    """
    A robot that drives 1 m from second 2 to 4 and closes its hand from second 6 to 7.
    """
    times = np.arange(0, 10, 0.02)
    origin = robot_track.TrackOrigin(source="test")
    poses = np.tile([0, 0, 0, 0, 0, 0, 1.0], (len(times), 1))
    poses[:, 0] = np.interp(times, [2, 4], [0, 1])
    key = robot_track.FrameOrigin.WORLD.frame_key(frame=origin.base_frame)
    return robot_track.RobotTrack(
        times=times,
        joints={origin.hand_joint: np.interp(times, [6, 7], [1.0, 0.0])},
        frames={key: robot_track.PoseSeries(values=poses)},
        origin=origin,
    )


# %% poses and tracks


def test_chained_poses_are_multiplied_transformations(robot_track: ModuleType):
    pose_series = robot_track.PoseSeries
    turned = np.eye(4)
    turned[:3, :3] = Rotation.from_euler("z", 90, degrees=True).as_matrix()
    turned[:3, 3] = [1, 2, 3]
    moved = np.eye(4)
    moved[:3, 3] = [1, 0, 0]

    chained = pose_series.from_matrices(matrices=[turned]).chain(
        child=pose_series.from_matrices(matrices=[moved])
    )

    expected = pose_series.from_matrices(matrices=[turned @ moved])
    np.testing.assert_allclose(chained.values, expected.values, atol=1e-12)


def test_a_saved_track_is_read_back(track, tmp_path: Path):
    file = tmp_path / "track.npz"

    track.save(file=file)
    loaded = type(track).from_file(file=file)

    assert loaded.origin == track.origin
    np.testing.assert_array_equal(loaded.times, track.times)
    [key] = track.frames
    np.testing.assert_array_equal(loaded.frames[key].values, track.frames[key].values)
    hand = track.origin.hand_joint
    np.testing.assert_array_equal(loaded.joints[hand], track.joints[hand])


def test_the_events_are_found_when_they_happen(robot_track: ModuleType, track):
    events = track.find_events()

    assert [event.event for event in events] == [
        robot_track.RunEvent.BASE_STARTS,
        robot_track.RunEvent.BASE_STOPS,
        robot_track.RunEvent.HAND_CLOSES,
    ]
    seconds = [event.seconds for event in events]
    np.testing.assert_allclose(seconds, [2, 4, 6.5], atol=0.3)


# %% comparing


def test_a_run_does_not_differ_from_itself(compare_tracks: ModuleType, track):
    comparison = compare_tracks.RunComparison(
        real=track, simulated=track, alignment=compare_tracks.Alignment.TIME
    )

    largest = [deviation.values.max() for deviation in comparison.compute_deviations()]

    np.testing.assert_allclose(largest, 0, atol=1e-5)


def test_a_late_joint_shows_its_delay(compare_tracks: ModuleType, track):
    late = track.interpolate(times=track.times - 0.2)
    late.times = track.times

    comparison = compare_tracks.RunComparison(
        real=track, simulated=late, alignment=compare_tracks.Alignment.TIME
    )

    deviation = comparison.compute_joint_deviation(joint=track.origin.hand_joint)
    assert deviation.delay == pytest.approx(0.2, abs=0.011)


def test_a_slower_run_is_matched_by_its_motion(compare_tracks: ModuleType, track):
    slower = track.interpolate(times=track.times)
    slower.times = 1.5 * track.times

    comparison = compare_tracks.RunComparison(
        real=track, simulated=slower, alignment=compare_tracks.Alignment.MOTION
    )

    is_driving = (comparison.times > 2.2) & (comparison.times < 3.8)
    np.testing.assert_allclose(
        comparison.simulated_times[is_driving],
        1.5 * comparison.times[is_driving],
        atol=0.1,
    )


# %% goals


@pytest.mark.parametrize(
    ("real", "simulated", "verdict"),
    [
        ([0.0, 0.0], [0.01, 0.0], "SAME"),
        ([0.0, 0.0], [0.03, 0.0], "UNCERTAIN"),
        ([0.0, 0.0], [0.05, 0.0], "DIFFERENT"),
        (True, False, "DIFFERENT"),
        (None, True, "UNKNOWN"),
    ],
)
def test_the_uncertainty_of_the_real_value_counts(
    compare_tracks: ModuleType, real, simulated, verdict: str
):
    goal = compare_tracks.GoalComparison(
        name="placed",
        real=real,
        simulated=simulated,
        tolerance=0.03,
        real_uncertainty=0.01,
    )

    assert goal.verdict == compare_tracks.Verdict[verdict]
