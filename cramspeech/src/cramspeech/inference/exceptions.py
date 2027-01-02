"""
The errors of reading a world to plan on.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException


# %% worlds
@dataclass(kw_only=True)
class NotExactlyOneRobot(DataclassException):
    """
    Raised when a world that should say where the robot stands has no or several robots.
    """

    robot_count: int
    """
    How many robots the world has.
    """

    def error_message(self) -> str:
        return f"The world has {self.robot_count} robots instead of one."

    def suggest_correction(self) -> str:
        return "Add the robot that carries out the plan, and no other, to the world."


@dataclass(kw_only=True)
class RobotNotInAnyRoom(DataclassException):
    """
    Raised when the robot stands outside the floor plan of every room in the world.
    """

    robot_name: str
    """
    The name of the robot that lies outside every room.
    """

    def error_message(self) -> str:
        return f"Robot '{self.robot_name}' does not stand in any room."

    def suggest_correction(self) -> str:
        return "Place the robot over a room floor plan or add room annotations."
