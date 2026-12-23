"""
The exceptions raised by the core actions.
"""

from __future__ import annotations

from dataclasses import dataclass

from typing_extensions import TYPE_CHECKING

from coraplex.plans.failures import PlanFailure
from krrood.exceptions import DataclassException

if TYPE_CHECKING:
    from coraplex.robot_plans.actions.core.misc import DetectAction
    from krrood_spatial_math.spatial_types_2_dimensional import (
        Point2Dimensional,
        Pose2Dimensional,
    )
    from semantic_digital_twin.robots.robot_part_mixins import HasTwoFingers
    from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
    from semantic_digital_twin.world_description.world_entity import Body

# %% detecting


@dataclass(kw_only=True)
class DetectionTargetMissing(DataclassException):
    """
    Raised when a detection is given neither the type of object to look for nor the box
    to look in.
    """

    instance: DetectAction
    """
    The detection that has no target.
    """

    def error_message(self) -> str:
        return f"{self.instance} has neither an object type nor a detection box."

    def suggest_correction(self) -> str:
        return "provide the type of object to detect, a box to detect in, or both."


# %% sending the fingers to a width


@dataclass(kw_only=True)
class WidthBeyondGripperOpening(DataclassException):
    """
    Raised when the fingers of a gripper are sent to a width wider than the gripper
    opens.
    """

    gripper: HasTwoFingers
    """
    The gripper whose fingers were sent.
    """

    width: float
    """
    How far apart the fingertips' facing surfaces were sent to stand, in metres.
    """

    def error_message(self) -> str:
        return (
            f"{self.gripper.name} opens only {self.gripper.separation_when_open:.3f} m "
            f"wide, but its fingers were sent {self.width:.3f} m apart."
        )

    def suggest_correction(self) -> str:
        return (
            "grasp the object across a side narrower than the gripper opens, or with a "
            "gripper that opens wider."
        )


# %% driving along a planned path


@dataclass(kw_only=True)
class NavigationGoalOutsideFreeSpace(PlanFailure):
    """
    Raised when a drive along a planned path is sent to a goal its base cannot stand on,
    because furniture or a wall is too close to it or it lies beyond the floor the robot
    drives on.
    """

    goal: Pose2Dimensional
    """
    The goal the drive was sent to.
    """

    def error_message(self) -> str:
        """
        :return: Where the goal lies, in place of the generic message of
            :meth:`~coraplex.plans.failures.PlanFailure.error_message`.
        """
        return (
            f"The navigation goal at {self.goal.position} lies outside the free space "
            f"the robot's base can stand in."
        )

    def suggest_correction(self) -> str:
        """
        :return: How to choose a goal the base can stand at, where
            :meth:`~coraplex.plans.failures.PlanFailure.suggest_correction` suggests
            nothing.
        """
        return (
            "choose a goal farther from furniture and walls, or a smaller obstacle "
            "clearance."
        )


@dataclass(kw_only=True)
class NoPathToNavigationGoal(PlanFailure):
    """
    Raised when a drive along a planned path is sent to a goal its base can stand on,
    but no free path leads there from where the drive starts.
    """

    start_position: Point2Dimensional
    """
    Where the drive starts.
    """

    goal: Pose2Dimensional
    """
    The goal the drive was sent to.
    """

    def error_message(self) -> str:
        """
        :return: Where the drive starts and ends, in place of the generic message of
            :meth:`~coraplex.plans.failures.PlanFailure.error_message`.
        """
        return (
            f"No free path leads from {self.start_position} to the navigation goal at "
            f"{self.goal.position}."
        )

    def suggest_correction(self) -> str:
        """
        :return: How to choose a goal the base can drive to, where
            :meth:`~coraplex.plans.failures.PlanFailure.suggest_correction` suggests
            nothing.
        """
        return (
            "choose a goal that is not closed off by furniture or walls, or a smaller "
            "obstacle clearance."
        )


# %% turning on the spot for the localization


@dataclass(kw_only=True)
class TurningAngleOutOfRange(DataclassException):
    """
    Raised when a localization is to turn the base to each side by an angle that is not
    above zero and below a quarter turn.
    """

    turning_angle: float
    """
    How far the base was to turn to each side, in radians.
    """

    def error_message(self) -> str:
        return (
            f"A localization cannot turn the base by {self.turning_angle} rad to each "
            f"side: a sweep from one side to the other spans twice that angle, and a "
            f"turn of half a circle or more is driven the shorter way round instead."
        )

    def suggest_correction(self) -> str:
        return "turn by an angle above 0 and below a quarter turn, pi/2 rad."


@dataclass(kw_only=True)
class SweepCountNotPositive(DataclassException):
    """
    Raised when a localization is to sweep the base from its left to its right fewer
    than once.
    """

    sweep_count: int
    """
    How often the base was to sweep from its left to its right.
    """

    def error_message(self) -> str:
        return (
            f"A localization cannot sweep the base {self.sweep_count} times from its "
            f"left to its right."
        )

    def suggest_correction(self) -> str:
        return "sweep the base at least once."


# %% screwing


@dataclass(kw_only=True)
class MissingHelicalScrewConnection(DataclassException):
    """
    Raised when a screw body has no helical
    :class:`~semantic_digital_twin.world_description.connections.ScrewAxisConnection`
    ancestor to drive.
    """

    body: Body
    """
    The body expected to hang from a helical
    :class:`~semantic_digital_twin.world_description.connections.ScrewAxisConnection`.
    """

    def error_message(self) -> str:
        return f"{self.body.name} has no helical ScrewAxisConnection ancestor to drive."

    def suggest_correction(self) -> str:
        return (
            "connect the screw body to its counterpart with a helical "
            "ScrewAxisConnection."
        )


@dataclass(kw_only=True)
class NegativeScrewTurns(DataclassException):
    """
    Raised when a non-negative revolution count for screwing inwards is given as
    negative.
    """

    turns: float
    """
    The negative revolution count that was given.
    """

    def error_message(self) -> str:
        return f"turns must not be negative, got {self.turns}."

    def suggest_correction(self) -> str:
        return "pass non-negative turns, or pass a signed travel_distance."


@dataclass(kw_only=True)
class NonToolGraspForScrewing(DataclassException):
    """
    Raised when a screwing action receives a tool grasp whose graspable is not a
    :class:`~semantic_digital_twin.semantic_annotations.semantic_annotations.Tool`.
    """

    graspable: IsGraspable
    """
    The graspable passed as the held tool.
    """

    def error_message(self) -> str:
        return (
            f"Expected tool_grasp.graspable to be a Tool, got "
            f"{type(self.graspable).__name__}."
        )

    def suggest_correction(self) -> str:
        return "pass a GraspCandidate on a Tool such as a Screwdriver."
