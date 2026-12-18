"""
Exceptions raised by the laundry annotators.
"""

from __future__ import annotations

# %% Imports
from dataclasses import dataclass

from typing_extensions import TYPE_CHECKING

from robokudo.exceptions import RoboKudoError

if TYPE_CHECKING:
    from semantic_digital_twin.world_description.world_entity import Body


# %% cloth unfolding
@dataclass(kw_only=True)
class ClothMaskMissing(RoboKudoError, ValueError):
    """
    A detected cloth has no mask to outline it by.
    """

    annotator_name: str
    """
    Name of the annotator that detected the cloth.
    """

    def error_message(self) -> str:
        return f"{self.annotator_name} detected a cloth without segmenting it."

    def suggest_correction(self) -> str:
        return f"enable 'precision_mode' of {self.annotator_name}."


# %% laundry pickup
@dataclass(kw_only=True)
class CameraImageAxisVertical(RoboKudoError, ValueError):
    """
    The camera's image is turned so that its horizontal axis points straight up or down,
    which leaves no horizontal direction for a gripper to close along.
    """

    def error_message(self) -> str:
        return "The image's horizontal axis points straight up or down in the world."

    def suggest_correction(self) -> str:
        return "turn the camera so that its image is not rolled by a quarter turn."


@dataclass(kw_only=True)
class LaundryBasketNotAnnotated(RoboKudoError, LookupError):
    """
    A grasp on laundry was found in a basket whose body in the world is not annotated as
    a :class:`~semantic_digital_twin.semantic_annotations.semantic_annotations.LaundryBasket`.
    """

    body: Body
    """
    The body the world connector made of the basket.
    """

    def error_message(self) -> str:
        return f"The body {self.body.name} has no laundry basket annotation to record the grasp on."

    def suggest_correction(self) -> str:
        return (
            "map the laundry basket class to LaundryBasket in a SemanticAnnotationConnector "
            "that runs before the grasp is recorded."
        )


@dataclass(kw_only=True)
class FloorPlaneMissing(RoboKudoError, LookupError):
    """
    Laundry heights are measured from the floor, but no plane was detected in the CAS.
    """

    def error_message(self) -> str:
        return "No floor plane was detected to measure the laundry's height from."

    def suggest_correction(self) -> str:
        return "run a PlaneAnnotator before the LaundryGraspPoseAnnotator."


@dataclass(kw_only=True)
class GripperOpeningMissing(RoboKudoError, ValueError):
    """
    The laundry grasp keeps the gripper's fingers clear of the basket's walls, but no
    maximum opening of the gripper was configured, and RoboKudo's world holds no single
    two-fingered gripper to read it off.
    """

    gripper_count: int
    """
    How many two-fingered grippers RoboKudo's world holds.
    """

    def error_message(self) -> str:
        return (
            "The LaundryGraspPoseAnnotator has no gripper_maximum_opening, and "
            f"RoboKudo's world holds {self.gripper_count} two-fingered grippers."
        )

    def suggest_correction(self) -> str:
        return (
            "join the world of the robot in use, which has to have one two-fingered "
            "gripper, or set the descriptor's gripper_maximum_opening."
        )


# %% T-shirt keypoints


@dataclass(kw_only=True)
class SurfacePlaneMissing(RoboKudoError, LookupError):
    """
    T-shirt keypoints are placed on the surface the shirt lies on, but no plane was
    detected in the CAS.
    """

    def error_message(self) -> str:
        return "No plane was detected to place the T-shirt's keypoints on."

    def suggest_correction(self) -> str:
        return "run a PlaneAnnotator before the TShirtKeypointAnnotator."


@dataclass(kw_only=True)
class TShirtNotAnnotated(RoboKudoError, LookupError):
    """
    Keypoints were found on a T-shirt whose body in the world is not annotated as a
    :class:`~semantic_digital_twin.semantic_annotations.semantic_annotations.TShirt`.
    """

    body: Body
    """
    The body the world connector made of the T-shirt.
    """

    def error_message(self) -> str:
        return f"The body {self.body.name} has no T-shirt annotation to record the keypoints on."

    def suggest_correction(self) -> str:
        return (
            "map the T-shirt class to TShirt in a SemanticAnnotationConnector that runs "
            "before the keypoints are recorded."
        )
