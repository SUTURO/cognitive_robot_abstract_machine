"""
What the plan needs from the robot's arm: picking an object up and setting it down.

Marc's part: implement :class:`Manipulation` with the pick-up and place actions.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

from coraplex.robot_plans.actions.core.robot_body import ParkArmsAction
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from cramph.node import StatechartNode
    from krrood.entity_query_language.query.match import Match
    from semantic_digital_twin.robots.robot_parts import Arm
    from semantic_digital_twin.semantic_annotations.mixins import (
        HasRootBody,
        IsGraspable,
    )

# %% where an object goes


@dataclass(kw_only=True)
class PlacementTarget:
    """
    Where the robot sets an object down; the exact pose is left to the manipulation.
    """

    support: HasRootBody
    """
    What the object is set down on, such as a table or a shelf layer, or the trash can
    it is dropped into.
    """

    neighbour: HasRootBody | None = None
    """
    The object on :attr:`support` the object is set down next to; ``None`` for any free
    spot.
    """


# %% the interface


class Manipulation(ABC):
    """
    How the robot's arm handles objects.

    Its steps begin with the robot standing before the furniture, and may move the base
    from there. They end with the arm parked, so that the robot can drive on.
    """

    @abstractmethod
    def create_picking_up_steps(
        self, *, picked_object: IsGraspable, arm: Arm
    ) -> list[StatechartNode | Match]:
        """
        :param picked_object: The object, where the robot saw it.
        :param arm: The arm that takes the object, parked and holding nothing.
        :return: The steps after which ``arm`` holds ``picked_object``, at least one.
        """

    @abstractmethod
    def create_placing_steps(
        self, *, held_object: IsGraspable, target: PlacementTarget, arm: Arm
    ) -> list[StatechartNode | Match]:
        """
        :param held_object: The object ``arm`` holds.
        :param target: Where the object goes.
        :param arm: The arm that holds the object, parked.
        :return: The steps after which the object is at ``target`` and ``arm`` holds
            nothing, at least one.
        """


# %% the placeholder


class ManipulationPlaceholder(Manipulation):
    """
    Stands in for the manipulation: the robot only parks its arm, and every object stays
    where it is.
    """

    def create_picking_up_steps(
        self, *, picked_object: IsGraspable, arm: Arm
    ) -> list[StatechartNode | Match]:
        return [ParkArmsAction(arms=[arm])]

    def create_placing_steps(
        self, *, held_object: IsGraspable, target: PlacementTarget, arm: Arm
    ) -> list[StatechartNode | Match]:
        return [ParkArmsAction(arms=[arm])]
