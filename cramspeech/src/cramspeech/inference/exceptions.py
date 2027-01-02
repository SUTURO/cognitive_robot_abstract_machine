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


@dataclass(kw_only=True)
class OverlongConversation(PlanLanguageError):
    """
    A conversation that no longer fits into the context of the model before it gave a
    plan.
    """

    context_token_count: int
    """
    The most tokens the conversation may hold.
    """

    def error_message(self) -> str:
        return (
            f"The conversation has more than the {self.context_token_count} tokens the "
            "model can read."
        )

    def suggest_correction(self) -> str:
        return "Raise context_token_count or lower maximum_query_turn_count."
