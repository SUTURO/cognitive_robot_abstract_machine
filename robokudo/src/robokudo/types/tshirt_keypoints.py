"""
The keypoints of a garment, named as in the aRTF Clothes dataset and extended for hoods
and trousers, and the keypoints found on a T-shirt in one frame.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum

from krrood_spatial_math.spatial_types import Point3Dimensional

from robokudo.types.core import Annotation
from robokudo.types.cv import Point2D
from robokudo.types.laundry import DetectedClassName

# %% the keypoints


class Side(StrEnum):
    """
    The side of a garment a keypoint lies on, seen from the garment itself.
    """

    LEFT = "left"
    RIGHT = "right"

    @property
    def opposite(self) -> Side:
        """
        The other side.
        """
        return Side.RIGHT if self is Side.LEFT else Side.LEFT


class GarmentPart(StrEnum):
    """
    The part of a garment a keypoint belongs to; the sides of each part are named on
    their own.
    """

    TOP = "top"
    """
    The part worn on the upper body: T-shirts, hoodies and vests.
    """

    TROUSERS = "trousers"
    """
    The part worn on the legs.
    """


class GarmentKeypoint(StrEnum):
    """
    A physical point on a garment, which keeps its identity however it is folded. The
    members are in the order of the garment keypoint model: the aRTF Clothes dataset's
    twelve of T-shirts, the middle of the neck hem, the top of the hood, then the eight
    of trousers.
    """

    SHOULDER_LEFT = "shoulder_left"
    NECK_LEFT = "neck_left"
    NECK_RIGHT = "neck_right"
    SHOULDER_RIGHT = "shoulder_right"
    SLEEVE_RIGHT_TOP = "sleeve_right_top"
    SLEEVE_RIGHT_BOTTOM = "sleeve_right_bottom"
    ARMPIT_RIGHT = "armpit_right"
    WAIST_RIGHT = "waist_right"
    WAIST_LEFT = "waist_left"
    ARMPIT_LEFT = "armpit_left"
    SLEEVE_LEFT_BOTTOM = "sleeve_left_bottom"
    SLEEVE_LEFT_TOP = "sleeve_left_top"
    NECK_MIDDLE = "neck_middle"
    """
    The middle of the neck hem on the uppermost layer, front or back alike: the point
    best for grasping the neck.
    """
    HOOD_TOP = "hood_top"
    WAISTBAND_LEFT = "waistband_left"
    WAISTBAND_MIDDLE = "waistband_middle"
    WAISTBAND_RIGHT = "waistband_right"
    CROTCH = "crotch"
    HEM_LEFT_OUTER = "hem_left_outer"
    HEM_LEFT_INNER = "hem_left_inner"
    HEM_RIGHT_INNER = "hem_right_inner"
    HEM_RIGHT_OUTER = "hem_right_outer"

    @property
    def side(self) -> Side | None:
        """
        The side of the garment the keypoint lies on, or ``None`` for a keypoint on its
        middle line.
        """
        sides = [Side(word) for word in self.value.split("_") if word in tuple(Side)]
        return sides[0] if sides else None

    @property
    def garment_part(self) -> GarmentPart:
        """
        The part of the garment the keypoint belongs to.
        """
        trousers = (
            GarmentKeypoint.WAISTBAND_LEFT,
            GarmentKeypoint.WAISTBAND_MIDDLE,
            GarmentKeypoint.WAISTBAND_RIGHT,
            GarmentKeypoint.CROTCH,
            GarmentKeypoint.HEM_LEFT_OUTER,
            GarmentKeypoint.HEM_LEFT_INNER,
            GarmentKeypoint.HEM_RIGHT_INNER,
            GarmentKeypoint.HEM_RIGHT_OUTER,
        )
        return GarmentPart.TROUSERS if self in trousers else GarmentPart.TOP

    def on_side(self, *, side: Side) -> GarmentKeypoint:
        """
        :param side: A side of the garment.
        :return: This keypoint, or the same point on the other side, whichever lies on
            the given side; a keypoint on the middle line itself.
        """
        if self.side is None or self.side is side:
            return self
        return self.mirrored

    @property
    def mirrored(self) -> GarmentKeypoint:
        """
        The same point on the other side of the garment, which a detector confuses with
        this one when it takes the garment for its mirror image; a keypoint on the
        middle line is its own mirror image.
        """
        return GarmentKeypoint(
            "_".join(
                Side(word).opposite if word in tuple(Side) else word
                for word in self.value.split("_")
            )
        )


@dataclass(kw_only=True)
class TShirtKeypointPosition:
    """
    Where perception last found a keypoint of a T-shirt.
    """

    keypoint: GarmentKeypoint
    """
    The keypoint.
    """

    point: Point3Dimensional
    """
    The keypoint on the T-shirt's surface.
    """

    confidence: float
    """
    How sure the keypoint detector is of the keypoint, between 0 and 1; not a
    calibrated probability and not a distance.
    """


# %% what one frame shows


class TShirtClassName(DetectedClassName):
    """
    The class names a T-shirt is detected by.
    """

    T_SHIRT = "t-shirt"
    """
    A T-shirt, however it lies or is folded.
    """


@dataclass(kw_only=True)
class DetectedTShirtKeypoint:
    """
    A keypoint of a T-shirt found in one color image.
    """

    pixel: Point2D
    """
    The color image pixel the keypoint was found at.
    """

    position: TShirtKeypointPosition
    """
    The keypoint, where it lies in the world and how sure the detector is of it.
    """


@dataclass(kw_only=True)
class TShirtKeypointAnnotation(Annotation):
    """
    The keypoints found on a T-shirt in one frame, in the order of
    :class:`GarmentKeypoint`, leaving out those the detector was not sure enough of.
    """

    keypoints: list[DetectedTShirtKeypoint] = field(default_factory=list)
    """
    The keypoints found, each at most once.
    """
