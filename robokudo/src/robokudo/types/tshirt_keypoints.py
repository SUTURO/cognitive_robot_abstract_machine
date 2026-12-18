"""
The keypoints of a T-shirt, named as in the aRTF Clothes dataset the keypoint model is
trained on, and the keypoints found on a T-shirt in one frame.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum

from krrood_spatial_math.spatial_types import Point3
from robokudo.types.core import Annotation
from robokudo.types.cv import Point2D
from robokudo.types.laundry import DetectedClassName
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    TShirtLandmark,
)

# %% the keypoints


class Side(StrEnum):
    """
    The side of a T-shirt a keypoint lies on, seen from the shirt itself.
    """

    LEFT = "left"
    RIGHT = "right"

    @property
    def opposite(self) -> Side:
        """
        The other side.
        """
        return Side.RIGHT if self is Side.LEFT else Side.LEFT


class TShirtKeypoint(StrEnum):
    """
    A physical point on a T-shirt, which keeps its identity however the shirt is folded.

    The members, their values and their order are those of the aRTF Clothes dataset.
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

    @property
    def landmark(self) -> TShirtLandmark:
        """
        The landmark of the semantic digital twin at the keypoint.

        .. note::
           The model cannot tell the front of a T-shirt from its back, so it names the
           sides by where they lie in the image instead of by the wearer.
        """
        match self:
            case TShirtKeypoint.SHOULDER_LEFT:
                return TShirtLandmark.LEFT_SHOULDER
            case TShirtKeypoint.NECK_LEFT:
                return TShirtLandmark.LEFT_COLLAR
            case TShirtKeypoint.NECK_RIGHT:
                return TShirtLandmark.RIGHT_COLLAR
            case TShirtKeypoint.SHOULDER_RIGHT:
                return TShirtLandmark.RIGHT_SHOULDER
            case TShirtKeypoint.SLEEVE_RIGHT_TOP:
                return TShirtLandmark.RIGHT_SLEEVE_TOP
            case TShirtKeypoint.SLEEVE_RIGHT_BOTTOM:
                return TShirtLandmark.RIGHT_SLEEVE_BOTTOM
            case TShirtKeypoint.ARMPIT_RIGHT:
                return TShirtLandmark.RIGHT_ARMPIT
            case TShirtKeypoint.WAIST_RIGHT:
                return TShirtLandmark.RIGHT_HEM
            case TShirtKeypoint.WAIST_LEFT:
                return TShirtLandmark.LEFT_HEM
            case TShirtKeypoint.ARMPIT_LEFT:
                return TShirtLandmark.LEFT_ARMPIT
            case TShirtKeypoint.SLEEVE_LEFT_BOTTOM:
                return TShirtLandmark.LEFT_SLEEVE_BOTTOM
            case TShirtKeypoint.SLEEVE_LEFT_TOP:
                return TShirtLandmark.LEFT_SLEEVE_TOP

    @property
    def side(self) -> Side:
        """
        The side of the shirt the keypoint lies on.
        """
        (side,) = [Side(word) for word in self.value.split("_") if word in tuple(Side)]
        return side

    def on_side(self, *, side: Side) -> TShirtKeypoint:
        """
        :param side: A side of the shirt.
        :return: This keypoint, or the same point on the other side, whichever lies on
            the given side.
        """
        return self if self.side is side else self.mirrored

    @property
    def mirrored(self) -> TShirtKeypoint:
        """
        The same point on the other side of the shirt, which a detector confuses with
        this one when it takes the shirt for its mirror image.
        """
        return TShirtKeypoint(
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

    keypoint: TShirtKeypoint
    """
    The keypoint.
    """

    point: Point3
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
    :class:`TShirtKeypoint`, leaving out those the detector was not sure enough of.
    """

    keypoints: list[DetectedTShirtKeypoint] = field(default_factory=list)
    """
    The keypoints found, each at most once.
    """
