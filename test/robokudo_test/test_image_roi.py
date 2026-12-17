"""
Tests for image regions and their masks.
"""

from __future__ import annotations

# %% imports
import numpy

from robokudo.types.cv import ImageROI, Point2D, Rect
from semantic_digital_twin.datastructures.camera_resolution import CameraResolution


# %% masks in the image


def test_the_mask_is_placed_at_its_position_in_the_image() -> None:
    """
    A mask retains its shape and values in the surrounding image.
    """
    region = ImageROI(
        roi=Rect(pos=Point2D(x=1, y=1), width=2, height=2),
        mask=numpy.array([[0, 255], [255, 0]], dtype=numpy.uint8),
    )

    image_mask = region.place_mask(image_resolution=CameraResolution(width=4, height=3))

    numpy.testing.assert_array_equal(
        image_mask,
        numpy.array([[0, 0, 0, 0], [0, 0, 255, 0], [0, 255, 0, 0]], dtype=numpy.uint8),
    )


def test_a_region_beyond_the_top_left_corner_places_the_mask_of_its_part_in_the_image() -> (
    None
):
    """
    A region starting left of and above the image holds the mask of the part inside the
    image, which is placed at the top left corner.
    """
    region = ImageROI(
        roi=Rect(pos=Point2D(x=-1, y=-1), width=3, height=3),
        mask=numpy.array([[255, 0], [0, 255]], dtype=numpy.uint8),
    )

    image_mask = region.place_mask(image_resolution=CameraResolution(width=4, height=3))

    numpy.testing.assert_array_equal(
        image_mask,
        numpy.array([[255, 0, 0, 0], [0, 255, 0, 0], [0, 0, 0, 0]], dtype=numpy.uint8),
    )
