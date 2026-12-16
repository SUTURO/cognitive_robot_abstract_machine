"""
The errors of the pick and place demos.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from m1.scene import ChallengeObject, KitchenFurniture

# %% clearing the dining table


@dataclass
class ObjectToShelveNotSeen(DataclassException):
    """
    Nothing the robot saw on the dining table belongs on a shelf.
    """

    shelved_category: type[IsGraspable]
    """
    The category of the objects that are put on a shelf.
    """

    seen_class_names: list[str]
    """
    The classes of the objects the robot saw on the dining table.
    """

    def error_message(self) -> str:
        return (
            f"None of the objects seen on the dining table, {self.seen_class_names}, "
            f"is a {self.shelved_category.__name__} to put on a shelf."
        )

    def suggest_correction(self) -> str:
        return (
            "Put the object to shelve onto the dining table, within the view of the "
            "robot standing before it."
        )


@dataclass
class ObjectToDiscardNotSeen(DataclassException):
    """
    Everything the robot saw on the dining table belongs on a shelf, so nothing is
    thrown away.
    """

    shelved_category: type[IsGraspable]
    """
    The category of the objects that are put on a shelf.
    """

    seen_class_names: list[str]
    """
    The classes of the objects the robot saw on the dining table.
    """

    def error_message(self) -> str:
        return (
            f"Every object seen on the dining table, {self.seen_class_names}, is a "
            f"{self.shelved_category.__name__}, so none is thrown away."
        )

    def suggest_correction(self) -> str:
        return (
            "Put an object to throw away onto the dining table, within the view of the "
            "robot standing before it."
        )


@dataclass
class DiscardedObjectNotSeen(DataclassException):
    """
    The robot saw nothing on the dining table as the class it throws away.
    """

    discarded_class_name: str
    """
    The class the object to throw away is seen as.
    """

    seen_class_names: list[str]
    """
    The classes of the objects the robot saw on the dining table.
    """

    def error_message(self) -> str:
        return (
            f"None of the objects seen on the dining table, {self.seen_class_names}, "
            f"is a {self.discarded_class_name} to throw away."
        )

    def suggest_correction(self) -> str:
        return (
            f"Put the {self.discarded_class_name} onto the dining table, within the "
            "view of the robot standing before it."
        )


# %% picking up one object


@dataclass
class ObjectNotOnTable(DataclassException):
    """
    The object to pick up stands on no table of the kitchen scene.
    """

    picked_object: ChallengeObject
    """
    The object the robot was to pick up.
    """

    def error_message(self) -> str:
        return (
            f"The {self.picked_object.spoken_name} stands on no table of the kitchen "
            "scene, so the robot has no place to pick it up from."
        )

    def suggest_correction(self) -> str:
        return "Choose an object that the kitchen scene puts on a table."


@dataclass
class ObjectToPickUpNotSeen(DataclassException):
    """
    The robot did not see the object to pick up where it should stand.
    """

    picked_object: ChallengeObject
    """
    The object the robot was to pick up.
    """

    furniture: KitchenFurniture
    """
    The furniture the object should stand on.
    """

    def error_message(self) -> str:
        return (
            f"The robot did not see the {self.picked_object.spoken_name} on the "
            f"{self.furniture.spoken_name}."
        )

    def suggest_correction(self) -> str:
        return (
            f"Put the {self.picked_object.spoken_name} onto the "
            f"{self.furniture.spoken_name}, within the view of the robot standing "
            "before it, and check that RoboKudo is running."
        )


@dataclass(kw_only=True)
class NotExactlyOneObjectSeen(DataclassException):
    """
    The robot was to pick up the one object on a table, but saw none or several there.
    """

    seen_objects: list[ChallengeObject]
    """
    The objects the robot saw on the table.
    """

    furniture: KitchenFurniture
    """
    The table the robot looked at.
    """

    def error_message(self) -> str:
        if not self.seen_objects:
            return f"The robot saw no object on the {self.furniture.spoken_name}."
        spoken_names = ", ".join(
            seen_object.spoken_name for seen_object in self.seen_objects
        )
        return (
            f"The robot saw {len(self.seen_objects)} objects on the "
            f"{self.furniture.spoken_name}, {spoken_names}, and does not know which "
            "one to pick up."
        )

    def suggest_correction(self) -> str:
        return (
            f"Leave exactly one object on the {self.furniture.spoken_name}, within the "
            "view of the robot standing before it, and check that RoboKudo is running."
        )
