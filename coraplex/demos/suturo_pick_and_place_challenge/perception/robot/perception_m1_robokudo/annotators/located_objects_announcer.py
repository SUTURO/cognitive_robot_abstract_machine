"""
Says the detected objects one by one, each with where it lies, through the robot's
voice.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum

from robokudo.annotators.detected_objects_announcer import DetectedObjectsAnnouncer
from robokudo.cas import CASViews
from robokudo.types.annotation import Classification
from robokudo.types.scene import ObjectHypothesis

# %% where an object lies


class HorizontalRegion(StrEnum):
    """
    The third of a width, such as the camera image or a shelf layer, an object lies in,
    as the robot sees it, by the phrase that locates the object there.
    """

    LEFT = "on the left"
    MIDDLE = "in the middle"
    RIGHT = "on the right"

    @classmethod
    def from_horizontal_fraction(
        cls, *, horizontal_fraction: float
    ) -> HorizontalRegion:
        """
        :param horizontal_fraction: Where across the width a point lies, from 0 at the
            left edge to 1 at the right edge; points beyond an edge lie in the outer
            third.
        :return: The region the point lies in.
        """
        regions = list(cls)
        return regions[min(int(horizontal_fraction * len(regions)), len(regions) - 1)]


@dataclass(kw_only=True)
class LocatedObject:
    """
    A detected object and the third of a width it lies in, as the robot sees it.
    """

    class_name: str
    """
    The class the object is detected as.
    """

    region: HorizontalRegion
    """
    The third of the width the object lies in.
    """

    @property
    def spoken_class_name(self) -> str:
        """
        The class of the object, as the robot says it.
        """
        return self.class_name.replace("_", " ")

    def describe(self) -> str:
        """
        :return: The object with its English article and where it lies, such as "an
            apple on the left".
        """
        article = "an" if self.spoken_class_name[0] in "aeiou" else "a"
        return f"{article} {self.spoken_class_name} {self.region}"

    @classmethod
    def join_descriptions(
        cls, *, located_objects: list[LocatedObject], unnamed_object_count: int = 0
    ) -> str:
        """
        :param located_objects: The objects to name, in the order they are named.
        :param unnamed_object_count: How many more objects are only counted.
        :return: The descriptions of ``located_objects`` as one English enumeration, such
            as "a cup on the left, an apple in the middle and 2 more objects".
        """
        phrases = [located_object.describe() for located_object in located_objects]
        if unnamed_object_count == 1:
            phrases.append("1 more object")
        if unnamed_object_count > 1:
            phrases.append(f"{unnamed_object_count} more objects")
        if len(phrases) == 1:
            return phrases[0]
        return f"{', '.join(phrases[:-1])} and {phrases[-1]}"


# %% announcer


class LocatedObjectsAnnouncer(DetectedObjectsAnnouncer):
    """
    Has the robot say a sentence such as "I see a cup on the left and an apple in the
    middle." naming the classified object hypotheses in the CAS from left to right.
    """

    def describe_detected_objects(self) -> str:
        """
        Unlike :meth:`DetectedObjectsAnnouncer.describe_detected_objects`, names every
        object on its own, from left to right, with the :class:`HorizontalRegion` of the
        camera image it lies in.
        """
        hypotheses_from_left = sorted(
            self.get_cas().filter_annotations_by_type(ObjectHypothesis),
            key=lambda hypothesis: self.horizontal_fraction(hypothesis=hypothesis),
        )
        located_objects = [
            LocatedObject(
                class_name=annotation.classname,
                region=HorizontalRegion.from_horizontal_fraction(
                    horizontal_fraction=self.horizontal_fraction(hypothesis=hypothesis)
                ),
            )
            for hypothesis in hypotheses_from_left
            for annotation in hypothesis.annotations
            if isinstance(annotation, Classification)
        ]
        if not located_objects:
            return super().describe_detected_objects()
        return (
            f"I see {LocatedObject.join_descriptions(located_objects=located_objects)}."
        )

    def horizontal_fraction(self, *, hypothesis: ObjectHypothesis) -> float:
        """
        :param hypothesis: An object hypothesis in the CAS.
        :return: Where across the color image the center of the bounding box of
            ``hypothesis`` lies, from 0 at the left edge to 1 at the right edge.
        """
        bounding_box = hypothesis.roi.roi
        image_width = self.get_cas().get(CASViews.COLOR_IMAGE).shape[1]
        return (bounding_box.pos.x + bounding_box.width / 2) / image_width
