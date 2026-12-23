"""
Errors raised while generating the synthetic garment keypoint dataset.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from experiments.garment_keypoint_dataset.garment import GarmentCategory

# %% generation


@dataclass(kw_only=True)
class SceneGenerationFailed(DataclassException, RuntimeError):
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


# %% folding


@dataclass(kw_only=True)
class GarmentCategoryWithoutFolds(DataclassException, KeyError):
    """
    A garment was to be folded whose category no fold sampler was given for.
    """

    category: GarmentCategory
    """
    The garment's category.
    """

    def error_message(self) -> str:
        return f"No fold sampler folds garments of the category {self.category}."

    def suggest_correction(self) -> str:
        return "give FoldSamplerByCategory a sampler for every category it is shown."
