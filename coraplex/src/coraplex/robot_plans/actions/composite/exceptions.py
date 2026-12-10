"""
Errors the composite robot actions raise when the world leaves them nothing to carry
out.
"""

from __future__ import annotations

from dataclasses import dataclass

from typing_extensions import TYPE_CHECKING

from coraplex.plans.failures import PlanFailure

if TYPE_CHECKING:
    from coraplex.robot_plans.actions.composite.searching import FindPersonAction

# %% finding a person


@dataclass(kw_only=True)
class NoFreeSpotInFrontOfPerson(PlanFailure):
    """
    Raised when furniture or objects block every place in front of a person, within the
    viewing distances, where the robot's base could stand to face them.
    """

    finding: FindPersonAction
    """
    The finding that found no place to stand.
    """

    def error_message(self) -> str:
        return (
            f"No place between {self.finding.minimum_viewing_distance} m and "
            f"{self.finding.maximum_viewing_distance} m in front of "
            f"'{self.finding.person.name}' is free for the robot's base to stand in."
        )

    def suggest_correction(self) -> str:
        return (
            "clear the space in front of the person, widen the viewing distances, or "
            "lower the obstacle clearance."
        )
