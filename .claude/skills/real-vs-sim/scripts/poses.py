"""
Series of poses, one per moment.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from typing_extensions import Self


@dataclass(kw_only=True)
class PoseSeries:
    """
    The poses of a frame over time, all given in the same other frame.
    """

    values: np.ndarray
    """
    One row per moment: the position in metres and the orientation as a quaternion, in
    the order x, y, z, qx, qy, qz, qw.
    """

    @classmethod
    def from_matrices(cls, *, matrices: list[np.ndarray]) -> Self:
        """
        :param matrices: The homogeneous transformation of each moment.
        """
        stacked = np.array(matrices)
        quaternions = Rotation.from_matrix(stacked[:, :3, :3]).as_quat()
        return cls(values=np.hstack([stacked[:, :3, 3], quaternions]))

    @classmethod
    def from_constant(cls, *, pose: np.ndarray, count: int) -> Self:
        """
        :param pose: The pose at every moment.
        :param count: The number of moments.
        """
        return cls(values=np.tile(pose, (count, 1)))

    @property
    def positions(self) -> np.ndarray:
        """
        The positions in metres, one per row.
        """
        return self.values[:, :3]

    @property
    def orientations(self) -> Rotation:
        """
        The orientations.
        """
        return Rotation.from_quat(self.values[:, 3:])

    @property
    def yaw_angles(self) -> np.ndarray:
        """
        The rotations about the vertical axis in radians, without jumps of a full turn.
        """
        return np.unwrap(self.orientations.as_euler("xyz")[:, 2])

    def interpolate(self, *, known_times: np.ndarray, times: np.ndarray) -> PoseSeries:
        """
        :param known_times: The moments of this series.
        :param times: The moments to know the poses at; those outside the known ones get
            the first or last pose.
        """
        if len(known_times) == 1:
            return PoseSeries.from_constant(pose=self.values[0], count=len(times))
        inside = np.clip(times, known_times[0], known_times[-1])
        positions = [np.interp(inside, known_times, axis) for axis in self.positions.T]
        orientations = Slerp(known_times, self.orientations)(inside).as_quat()
        return PoseSeries(values=np.column_stack([*positions, orientations]))

    def chain(self, *, child: PoseSeries) -> PoseSeries:
        """
        :param child: Poses given in the frame of this series.
        :return: Those poses, given in the frame this series is given in.
        """
        positions = self.positions + self.orientations.apply(child.positions)
        orientations = (self.orientations * child.orientations).as_quat()
        return PoseSeries(values=np.hstack([positions, orientations]))

    def distances(self, *, other: PoseSeries) -> np.ndarray:
        """
        :return: How far the positions lie apart, in metres.
        """
        return np.linalg.norm(self.positions - other.positions, axis=1)

    def angles_between(self, *, other: PoseSeries) -> np.ndarray:
        """
        :return: The angles between the orientations, in radians.
        """
        return (self.orientations.inv() * other.orientations).magnitude()
