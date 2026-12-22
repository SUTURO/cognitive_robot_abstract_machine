"""
A synthetic camera frame of a laundry basket holding laundry, seen from straight above.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import numpy.typing as npt
from robokudo.cas import CAS
from robokudo.types.annotation import Classification, Plane
from robokudo.types.camera import RegisteredDepthImage
from robokudo.types.cv import Point2D, Rect
from robokudo.types.laundry import LaundryClassName
from robokudo.types.scene import ObjectHypothesis

from .table_from_above import TableFromAboveScene

# %% the scene


@dataclass(kw_only=True)
class LaundryBasketScene(TableFromAboveScene):
    """
    A camera one metre above the floor looks straight down into a square laundry basket.

    Its rim stands higher than the laundry inside, which lies flat but for one cone-
    shaped mound.
    """

    basket_region: Rect = field(
        default_factory=lambda: Rect.from_corner_points(x1=60, y1=60, x2=140, y2=140)
    )
    """
    The pixels the basket covers, rim included.
    """

    rim_width: int = 6
    """
    Width of the rim around the basket, in pixels.
    """

    rim_depth: int = 600
    """
    Distance from the camera to the top of the rim, in millimetres.
    """

    laundry_depth: int = 800
    """
    Distance from the camera to the flat part of the laundry, in millimetres.
    """

    peak_pixel: Point2D = field(default_factory=lambda: Point2D(x=110, y=90))
    """
    The pixel at which the laundry is highest.
    """

    peak_depth: int = 700
    """
    Distance from the camera to the peak of the laundry, in millimetres.
    """

    peak_radius: int = 10
    """
    Radius of the mound's base around the peak, in pixels.
    """

    basket_gray_level: int = 50
    """
    Brightness of the basket and the laundry in it.
    """

    mask_spill: int = 4
    """
    How many pixels a spilling segmentation reaches past the basket's left side onto the
    floor.
    """

    def color_image(self) -> npt.NDArray[np.uint8]:
        """
        :return: The basket on the floor.
        """
        image = self.table_image()
        left, top, right, bottom = self.basket_region.get_corner_points()
        image[top:bottom, left:right] = self.basket_gray_level
        return image

    def depth_image(self) -> npt.NDArray[np.uint16]:
        """
        :return: The distance to the floor, the rim, the laundry and its mound.
        """
        depth = self.table_depth_image()
        left, top, right, bottom = self.basket_region.get_corner_points()
        depth[top:bottom, left:right] = self.rim_depth
        rows, columns = np.mgrid[: self.image_size, : self.image_size]
        mound = np.clip(
            1.0
            - np.hypot(columns - self.peak_pixel.x, rows - self.peak_pixel.y)
            / self.peak_radius,
            0.0,
            None,
        )
        laundry_depth = (
            self.laundry_depth - (self.laundry_depth - self.peak_depth) * mound
        )
        inside_rim = (
            slice(top + self.rim_width, bottom - self.rim_width),
            slice(left + self.rim_width, right - self.rim_width),
        )
        depth[inside_rim] = np.round(laundry_depth[inside_rim])
        return depth

    def basket_mask(self) -> npt.NDArray[np.uint8]:
        """
        :return: The mask of the basket within its region as segmentation delivers it,
            covering the rim but not the laundry inside.
        """
        mask = np.full(
            (self.basket_region.height, self.basket_region.width),
            np.iinfo(np.uint8).max,
            dtype=np.uint8,
        )
        mask[self.rim_width : -self.rim_width, self.rim_width : -self.rim_width] = 0
        return mask

    def spilled_basket_region(self) -> Rect:
        """
        :return: The pixels a segmentation spilling onto the floor left of the basket
            covers.
        """
        left, top, right, bottom = self.basket_region.get_corner_points()
        return Rect.from_corner_points(
            x1=left - self.mask_spill, y1=top, x2=right, y2=bottom
        )

    def spilled_basket_mask(self) -> npt.NDArray[np.uint8]:
        """
        :return: The basket's mask within :meth:`spilled_basket_region`, also covering
            the floor left of the basket.
        """
        return np.pad(
            self.basket_mask(),
            ((0, 0), (self.mask_spill, 0)),
            constant_values=np.iinfo(np.uint8).max,
        )

    def laundry_region(self) -> Rect:
        """
        :return: The pixels the laundry covers, everything inside the rim.
        """
        left, top, right, bottom = self.basket_region.get_corner_points()
        return Rect.from_corner_points(
            x1=left + self.rim_width,
            y1=top + self.rim_width,
            x2=right - self.rim_width,
            y2=bottom - self.rim_width,
        )

    def laundry_mask(self) -> npt.NDArray[np.uint8]:
        """
        :return: The mask of the laundry within its region, as segmentation delivers it.
        """
        region = self.laundry_region()
        return np.full(
            (region.height, region.width), np.iinfo(np.uint8).max, dtype=np.uint8
        )

    def floor_plane(self) -> Plane:
        """
        :return: The floor the basket stands on, in the optical frame, as plane
            detection finds it.
        """
        return Plane(
            model=[
                0.0,
                0.0,
                1.0,
                -self.table_depth / RegisteredDepthImage.millimetres_per_metre,
            ]
        )


# %% what the detector finds in the scene


def detected_laundry(cas: CAS, region: Rect, mask: np.ndarray) -> ObjectHypothesis:
    """
    :return: Laundry as the open-vocabulary detector segments and classifies it, in the
        CAS.
    """
    hypothesis = ObjectHypothesis()
    hypothesis.roi.roi = region
    hypothesis.roi.mask = mask
    hypothesis.annotations.append(
        Classification(classname=LaundryClassName.CLOTHES, confidence=0.5)
    )
    cas.annotations.append(hypothesis)
    return hypothesis
