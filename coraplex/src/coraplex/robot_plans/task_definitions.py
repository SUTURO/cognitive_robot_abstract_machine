"""
Commands given to the robot in the GPSR challenge, split into the actions they perform
room by room.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from coraplex.robot_plans.actions.base import Action
from semantic_digital_twin.semantic_annotations.semantic_annotations import Room

# %% tasks


@dataclass(eq=False)
class Step:
    """
    One part of a command that is performed within a single room, such as picking up the
    milk in the kitchen.
    """

    rooms: set[type[Room]]
    """
    The kinds of room this step may be performed in.
    """

    actions: list[Action]
    """
    The actions of this step, in execution order.
    """


@dataclass(eq=False, kw_only=True)
class Carry:
    """
    The part of a command during which the robot holds an object in its hand.
    """

    pick_up: Step
    """
    The step of the command that takes the object into the hand.
    """

    put_down: Step
    """
    The step of the command that empties the hand again, not before :attr:`pick_up`.
    """


@dataclass(eq=False, kw_only=True)
class Command:
    """
    One command, such as "bring the milk to the living room", split into the steps it
    performs room by room.
    """

    instruction: str
    """
    What the goal of this task is, e.g. ``"bring the milk to the living room"``.
    """

    steps: list[Step]
    """
    The steps of this command, in the order they are performed.
    """

    carries: list[Carry] = field(default_factory=list)
    """
    The parts of the command during which the robot holds an object, in the order of
    :attr:`steps`.

    They must not overlap, which is not checked.
    """
