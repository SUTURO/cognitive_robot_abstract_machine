"""
The errors of the pick-and-place demonstration of milestone 1.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from semantic_digital_twin.semantic_annotations.mixins import IsGraspable

# %% handling objects


@dataclass
class ObjectNotPickedUp(DataclassException):
    """
    The robot was to set down an object it never picked up.
    """

    held_object: IsGraspable
    """
    The object the robot was to set down.
    """

    def error_message(self) -> str:
        return f"The robot never picked up {self.held_object.name}, so it cannot set it down."

    def suggest_correction(self) -> str:
        return "Pick the object up with the same manipulation before placing it."
