"""
Errors raised while generating the synthetic T-shirt keypoint dataset.
"""

from __future__ import annotations

from dataclasses import dataclass

from robokudo.exceptions import RoboKudoError

# %% generation


@dataclass(kw_only=True)
class SceneGenerationFailed(RoboKudoError, RuntimeError):
    """
    No random scene showed enough of a T-shirt for an image to be kept.
    """

    attempts: int
    """
    How many scenes were tried.
    """

    def error_message(self) -> str:
        return (
            f"None of {self.attempts} random scenes showed a T-shirt with enough "
            f"visible keypoints."
        )

    def suggest_correction(self) -> str:
        return (
            "bring the camera closer to the shirt with CameraPlacement, lower "
            "minimum_visible_keypoints or raise attempts_per_image."
        )
