"""
Exceptions raised by the laundry annotators.
"""

from __future__ import annotations

# %% Imports
from dataclasses import dataclass
from pathlib import Path

from robokudo.exceptions import RoboKudoError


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
    What is found on a T-shirt is placed on the surface the shirt lies on, but no plane
    was detected in the CAS.
    """

    def error_message(self) -> str:
        return "No plane was detected for the T-shirt to lie on."

    def suggest_correction(self) -> str:
        return "run a PlaneAnnotator before the annotators of T-shirts."


@dataclass(kw_only=True)
class KeypointModelMismatch(RoboKudoError, ValueError):
    """
    The keypoint model gives a heatmap for other keypoints than those of
    :class:`~robokudo.types.tshirt_keypoints.GarmentKeypoint`.
    """

    directory: Path
    """
    The directory the model was loaded from.
    """

    keypoint_count: int
    """
    The number of heatmaps the model gives.
    """

    def error_message(self) -> str:
        return (
            f"The keypoint model in {self.directory} gives {self.keypoint_count} "
            "heatmaps, not one per garment keypoint."
        )

    def suggest_correction(self) -> str:
        return "load a model trained on the garment keypoints, such as weights/garment_keypoints_2fold of robokudo_suturo."


# %% cloth edges


@dataclass(kw_only=True)
class ClothMaskMissing(RoboKudoError, ValueError):
    """
    The outline of a cloth is traced on its mask, but the cloth was detected without
    being segmented.
    """

    annotator_name: str
    """
    The name of the annotator that detected the cloth.
    """

    def error_message(self) -> str:
        return f"The cloth detected by {self.annotator_name} has no mask."

    def suggest_correction(self) -> str:
        return (
            "segment the detected objects, for example with the precision_mode of the "
            "OpenVocabularyObjectDetectionAnnotator."
        )
