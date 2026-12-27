"""
A synthetic camera frame of a folded cloth lying on a table, seen from straight above.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np
import numpy.typing as npt
from robokudo.types.cv import Rect
from semantic_digital_twin.datastructures.camera_model import PinholeCameraModel

from .table_from_above import TableFromAboveScene

# %% the scene


@dataclass(kw_only=True)
class FoldedClothScene(TableFromAboveScene):
    """
    A camera one metre above a table looks straight down at a rectangular pile of cloth
    of even height, which an arm above it may partly hide.
    """

    image_size: int = 400
    """
    Width and height of the color and depth images, in pixels.
    """

    focal_length: float = 300.0
    """
    The camera's focal length in pixels, which sees the table at about three millimetres
    per pixel.
    """

    cloth_region: Rect = field(
        default_factory=lambda: Rect.from_corner_points(x1=170, y1=180, x2=230, y2=220)
    )
    """
    The pixels the cloth covers where nothing hides it.
    """

    cloth_height: int = 40
    """
    How high the cloth stands above the table, in millimetres.
    """

    arm_region: Rect | None = None
    """
    The pixels an arm above the cloth covers, or ``None`` if there is no arm.
    """

    arm_depth: int = 600
    """
    Distance from the camera to the arm, in millimetres.
    """

    gray_level: int = 200
    """
    Brightness of the cloth and the arm.
    """

    @property
    def camera_model(self) -> PinholeCameraModel:
        """
        A camera with :attr:`focal_length`, centered on the image.
        """
        return replace(
            super().camera_model,
            focal_length_x=self.focal_length,
            focal_length_y=self.focal_length,
        )

    def color_image(self) -> npt.NDArray[np.uint8]:
        """
        :return: The cloth and the arm on the table.
        """
        image = self.table_image()
        image[self.cloth_mask() > 0] = self.gray_level
        if self.arm_region is not None:
            image[self.pixels_of(region=self.arm_region)] = self.gray_level
        return image

    def depth_image(self) -> npt.NDArray[np.uint16]:
        """
        :return: The distance to the table, the cloth and the arm.
        """
        depth = self.table_depth_image()
        depth[self.pixels_of(region=self.cloth_region)] = (
            self.table_depth - self.cloth_height
        )
        if self.arm_region is not None:
            depth[self.pixels_of(region=self.arm_region)] = self.arm_depth
        return depth

    def cloth_mask(self) -> npt.NDArray[np.uint8]:
        """
        :return: The part of the cloth the camera sees, as a mask of the whole image.
        """
        mask = np.zeros((self.image_size, self.image_size), dtype=np.uint8)
        mask[self.pixels_of(region=self.cloth_region)] = np.iinfo(np.uint8).max
        if self.arm_region is not None:
            mask[self.pixels_of(region=self.arm_region)] = 0
        return mask

    def cloth_side(self, *, column: int) -> float:
        """
        :param column: A pixel column of the image.
        :return: Where along the world's x-axis the cloth's top is seen in that column.
        """
        depth = (self.table_depth - self.cloth_height) / 1000
        camera_model = self.camera_model
        return (
            (column - float(camera_model.principal_point.x))
            / camera_model.focal_length_x
            * depth
        )

    @staticmethod
    def pixels_of(*, region: Rect) -> tuple[slice, slice]:
        """
        :return: The rows and columns of an image inside the region.
        """
        left, top, right, bottom = region.get_corner_points()
        return slice(top, bottom), slice(left, right)
