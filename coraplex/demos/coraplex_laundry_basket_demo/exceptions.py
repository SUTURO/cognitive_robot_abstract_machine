"""
The errors of the laundry basket demo.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException

# %% finding the basket


@dataclass(kw_only=True)
class LaundryBasketNotFound(DataclassException):
    """
    RoboKudo's doing-laundry engine found no laundry basket in any attempt of a run's
    search.
    """

    attempts: int
    """
    How often the engine was asked for the basket.
    """

    def error_message(self) -> str:
        return (
            f"RoboKudo's doing-laundry engine found no laundry basket in "
            f"{self.attempts} attempt(s)."
        )

    def suggest_correction(self) -> str:
        return (
            "Stand the basket in front of the washing machine, check that the engine runs and has "
            "joined the world the controller serves, and that the camera sees the "
            "basket."
        )
