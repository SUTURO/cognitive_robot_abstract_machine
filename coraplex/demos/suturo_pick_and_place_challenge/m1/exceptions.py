"""
The errors of the pick-and-place demonstration of milestone 1.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from semantic_digital_twin.semantic_annotations.mixins import (
        HasRootBody,
        IsGraspable,
    )

# %% handling objects


@dataclass(kw_only=True)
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


# %% perceiving objects


@dataclass(kw_only=True)
class SurfaceNotLookedAt(DataclassException):
    """
    The objects on a surface were asked for before the robot looked at it.
    """

    surface: HasRootBody
    """
    The table or shelf layer the robot never looked at.
    """

    def error_message(self) -> str:
        return (
            f"The robot never looked at {self.surface.name}, so it knows nothing on it."
        )

    def suggest_correction(self) -> str:
        return "Call see_objects for the surface before asking what stands on it."
