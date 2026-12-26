"""
A cloth engine whose cloth moves in a way tests can predict.
"""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy
from numpy.typing import NDArray

from physics_simulators.cloth_engine import ClothEngine


@dataclass(eq=False, kw_only=True)
class SinkingClothEngine(ClothEngine):
    """
    Lets every vertex nobody holds sink at the same speed, through whatever is below.
    """

    step_size: float = 0.01

    sinking_speed: float = 0.5
    """
    How fast free vertices sink, in metres per second.
    """

    vertex_weight: float = 2.0
    """
    How strongly each held vertex pulls downwards, in newtons.
    """

    def _prepare(self, *, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        self._apply_grips()

    def _apply_grips(self) -> None:
        self.velocities = numpy.tile(
            [0.0, 0.0, -self.sinking_speed], (len(self.positions), 1)
        )
        for grip in self.grips:
            self.velocities[grip.vertices] = 0.0

    def _simulate(
        self, *, model: mujoco.MjModel, data: mujoco.MjData, step_count: int
    ) -> None:
        self.positions = self.positions + self.velocities * step_count * self.step_size
        for grip in self.grips:
            self.positions[grip.vertices] = grip.world_P_vertices(
                model=model, data=data
            )

    def _compute_grip_forces(self) -> NDArray[numpy.float64]:
        held_count = sum(len(grip.vertices) for grip in self.grips)
        return numpy.tile([0.0, 0.0, -self.vertex_weight], (held_count, 1))
