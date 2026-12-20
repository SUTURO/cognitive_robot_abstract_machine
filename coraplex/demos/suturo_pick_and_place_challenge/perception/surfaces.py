"""
Where on a surface, such as a table or a shelf layer, a detected object stands, and how
the robot says it.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum

# %% where an object stands


class HorizontalRegion(StrEnum):
    """
    The third of a width, such as a table or a shelf layer, an object stands in, as the
    robot sees it, by the phrase that locates the object there.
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
    A detected object and the third of a width it stands in, as the robot sees it.
    """

    class_name: str
    """
    The class the object is detected as.
    """

    region: HorizontalRegion
    """
    The third of the width the object stands in.
    """

    @staticmethod
    def to_spoken_name(*, name: str) -> str:
        """
        :param name: A name with underscores between its words, such as a class the YOLO
            model detects or the name of a body.
        :return: ``name`` as the robot says it, such as "milk ja pack".
        """
        return name.replace("_", " ")

    def describe(self) -> str:
        """
        :return: The object with its English article and where it stands, such as "an
            apple on the left".
        """
        spoken_name = self.to_spoken_name(name=self.class_name)
        article = "an" if spoken_name[0] in "aeiou" else "a"
        return f"{article} {spoken_name} {self.region}"

    @classmethod
    def join_descriptions(
        cls, *, located_objects: list[LocatedObject], unnamed_object_count: int = 0
    ) -> str:
        """
        :param located_objects: The objects to name, in the order they are named.
        :param unnamed_object_count: How many more objects are only counted.
        :return: The descriptions of ``located_objects`` as one English enumeration, such
            as "a cup on the left, an apple in the middle and 2 more objects"; empty if
            there are none.
        """
        phrases = [located_object.describe() for located_object in located_objects]
        if unnamed_object_count == 1:
            phrases.append("1 more object")
        if unnamed_object_count > 1:
            phrases.append(f"{unnamed_object_count} more objects")
        if not phrases:
            return ""
        if len(phrases) == 1:
            return phrases[0]
        return f"{', '.join(phrases[:-1])} and {phrases[-1]}"
