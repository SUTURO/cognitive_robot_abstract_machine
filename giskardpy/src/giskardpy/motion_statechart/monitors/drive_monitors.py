"""
Monitors of the drive of a robot.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from datetime import timedelta

import numpy as np
from numpy.typing import NDArray

from cramph.data_types import ObservationStateValue
from cramph.node import SucceedsOnObservingTrue
from giskardpy.motion_statechart.graph_node import MotionStatechartNode
from semantic_digital_twin.world_description.connections import WheeledDrive

# %% standing still


@dataclass(eq=False, repr=False, kw_only=True)
class DriveStandstill(SucceedsOnObservingTrue, MotionStatechartNode):
    """
    Succeeds once the body :attr:`drive` carries has stood still for
    :attr:`observed_duration`.

    Judged by where the body is relative to the parent of the drive, so a base that
    rolls on without being commanded to counts as moving.
    """

    drive: WheeledDrive
    """
    The drive observed.
    """

    observed_duration: timedelta = timedelta(milliseconds=300)
    """
    How long the body has to stand still.
    """

    maximum_travel: float = 0.005
    """
    How far the body may move within :attr:`observed_duration`, in meters, to count as
    standing still.
    """

    maximum_turn: float = 0.01
    """
    How far the body may turn within :attr:`observed_duration`, in radians, to count as
    standing still.
    """

    recent_poses: deque[NDArray[np.float64]] = field(
        init=False, repr=False, default_factory=deque
    )
    """
    The poses of the body relative to the parent of the drive at the ticks of the last
    :attr:`observed_duration`, oldest first.
    """

    def on_start(self) -> None:
        """
        Forget the poses of an earlier run.
        """
        observed_ticks = round(
            self.observed_duration.total_seconds()
            / self.context.require_tick_duration()
        )
        self.recent_poses = deque(maxlen=observed_ticks + 1)

    def on_tick(self) -> ObservationStateValue:
        """
        Compare where the body is now with where it was :attr:`observed_duration` ago.
        """
        parent_T_body = self.context.world.compute_forward_kinematics_np(
            self.drive.parent, self.drive.child
        )
        self.recent_poses.append(parent_T_body.copy())
        if len(self.recent_poses) < self.recent_poses.maxlen:
            return ObservationStateValue.FALSE
        earlier_T_body = np.linalg.inv(self.recent_poses[0]) @ parent_T_body
        travel = np.linalg.norm(earlier_T_body[:2, 3])
        turn = abs(np.arctan2(earlier_T_body[1, 0], earlier_T_body[0, 0]))
        if travel > self.maximum_travel or turn > self.maximum_turn:
            return ObservationStateValue.FALSE
        return ObservationStateValue.TRUE
