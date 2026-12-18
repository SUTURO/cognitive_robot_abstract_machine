"""
Exceptions raised by semantic annotations.
"""

from __future__ import annotations

from dataclasses import dataclass

from typing_extensions import TYPE_CHECKING

from semantic_digital_twin.exceptions import UsageError

if TYPE_CHECKING:
    from semantic_digital_twin.semantic_annotations.semantic_annotations import (
        Cloth,
        TShirt,
        TShirtLandmark,
    )

# %% cloth


@dataclass(kw_only=True)
class PinchNotPerceived(UsageError):
    """
    Raised when a pinch on a cloth is asked for before perception found where to pinch
    it.
    """

    cloth: Cloth
    """
    The cloth that was to be pinched.
    """

    def error_message(self) -> str:
        return f"Perception has not found where to pinch '{self.cloth.name}'."

    def suggest_correction(self) -> str:
        return "Perceive the cloth before taking hold of it."


# %% garments


@dataclass(kw_only=True)
class LandmarkPositionUnknown(UsageError):
    """
    Raised when the position of a landmark of a T-shirt is asked for, but nobody knows
    where it lies.
    """

    t_shirt: TShirt
    """
    The T-shirt whose landmark was asked for.
    """

    landmark: TShirtLandmark
    """
    The landmark that was asked for.
    """

    def error_message(self) -> str:
        return f"Nobody knows where the {self.landmark} of '{self.t_shirt.name}' lies."

    def suggest_correction(self) -> str:
        return (
            "Observe the T-shirt from where the landmark can be seen, or bring the "
            "T-shirt into a shape that shows it."
        )
