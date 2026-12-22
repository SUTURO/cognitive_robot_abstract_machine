"""
The errors of reading a world to plan on, and of reading what a plan model writes.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException

from cramspeech.planning_core.exceptions import PlanLanguageError


# %% worlds
@dataclass(kw_only=True)
class UnknownRoomKind(DataclassException):
    """
    Raised when a world has a room that is of no known kind.
    """

    type_name: str
    """
    The type the world gives the room.
    """

    def error_message(self) -> str:
        return f"The room type {self.type_name!r} is of no known room kind."

    def suggest_correction(self) -> str:
        return "Add the kind to RoomKind."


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


# %% turns of a plan model
@dataclass(kw_only=True)
class MalformedToolCall(PlanLanguageError):
    """
    A turn that begins as a call of the world query tool but is none, such as one that
    was cut off.
    """

    tool_call_text: str
    """
    The turn as the model wrote it.
    """

    def error_message(self) -> str:
        return f"The turn {self.tool_call_text!r} is no call of the world query tool."

    def suggest_correction(self) -> str:
        return "Raise the number of tokens the model may write in one turn."
