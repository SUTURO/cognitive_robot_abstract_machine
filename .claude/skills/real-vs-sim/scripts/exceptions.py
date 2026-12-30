"""
The reasons a real and a simulated run cannot be compared.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from krrood.exceptions import DataclassException


@dataclass(kw_only=True)
class NoJointStates(DataclassException):
    """
    A bag holds no joint states, so the motion of the robot is unknown.
    """

    bag: Path
    """
    The bag.
    """

    def error_message(self) -> str:
        return f"The bag {self.bag} holds no joint states."

    def suggest_correction(self) -> str:
        return "Record the joint states of the robot as well."


@dataclass(kw_only=True)
class NothingMoves(DataclassException):
    """
    The real robot hardly moves, so there is nothing to match two runs by.
    """

    smallest_motion: float
    """
    The motion, in radians or metres, a joint or the base has to exceed.
    """

    def error_message(self) -> str:
        return (
            "No joint that both runs know, nor the base, moves by more than "
            f"{self.smallest_motion}."
        )

    def suggest_correction(self) -> str:
        return "Compare the runs by time instead of by motion."


@dataclass(kw_only=True)
class NothingRecorded(DataclassException):
    """
    A demo ended without stepping a simulation.
    """

    demo: Path
    """
    The file of the demo.
    """

    def error_message(self) -> str:
        return f"{self.demo} never called MujocoSim.step_simulation."

    def suggest_correction(self) -> str:
        return "Run a demo that steps its physics, with its options set to simulation."
