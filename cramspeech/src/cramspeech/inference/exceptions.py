"""
The errors of reading a world to plan on, and of reading what a plan model writes.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException

from cramspeech.planning_core.exceptions import PlanLanguageError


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


# %% turns of a plan model
@dataclass(kw_only=True)
class UnfinishedTurn(PlanLanguageError):
    """
    A turn that was cut off because the model ran out of tokens.
    """

    turn_text: str
    """
    The turn as the model wrote it.
    """

    def error_message(self) -> str:
        return f"The turn {self.turn_text!r} is cut off."

    def suggest_correction(self) -> str:
        return "Raise maximum_output_token_count or context_token_count."
