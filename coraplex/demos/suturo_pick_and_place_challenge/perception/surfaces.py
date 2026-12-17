"""
The surfaces objects stand on, such as a table or the shelf layers of the cupboard, how
the robot looks at them, and how it says what stands on them.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, StrEnum

from coraplex.robot_plans.actions.core.navigation import LookAtAction
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction
from cramph.composites import Sequence
from krrood_spatial_math.spatial_types import Pose
from semantic_digital_twin.datastructures.definitions import TorsoState

from perception.shelf_ontology import ShelfPhrase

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

    @classmethod
    def from_leftward_offset(
        cls, *, leftward_offset: float, width: float
    ) -> HorizontalRegion:
        """
        :param leftward_offset: How far left of the robot's base a point lies, in meters.
        :param width: How wide the surface is, in meters; the robot stands centered
            before it.
        :return: The region the point lies in.
        """
        return cls.from_horizontal_fraction(
            horizontal_fraction=0.5 - leftward_offset / width
        )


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


# %% looking at a surface


@dataclass(kw_only=True, frozen=True)
class SurfaceView:
    """
    A surface objects stand on, such as a table or a shelf layer, and how the robot
    raises its torso to look at it.
    """

    height: float
    """
    How high above the floor the top of the surface lies, in meters.
    """

    torso_state: TorsoState
    """
    How far the robot raises its torso while it looks at the surface.
    """

    def create_look_action(self, *, look_target: Pose) -> Sequence:
        """
        :param look_target: Where on the surface the robot looks.
        :return: The node moving the torso to :attr:`torso_state`, then looking at
            ``look_target``.
        """
        return Sequence(
            nodes=[
                MoveTorsoAction(torso_state=self.torso_state),
                LookAtAction(look_target=look_target),
            ]
        )


class CupboardShelfLayer(Enum):
    """
    The shelf layers of the IKEA cupboard of the RoboCup lab, from the top down.
    """

    TOP = SurfaceView(height=1.47, torso_state=TorsoState.HIGH)
    UPPER_MIDDLE = SurfaceView(height=1.06, torso_state=TorsoState.MID)
    LOWER_MIDDLE = SurfaceView(height=0.54, torso_state=TorsoState.LOW)
    BOTTOM = SurfaceView(height=0.10, torso_state=TorsoState.LOW)


# %% saying what stands on a shelf layer


@dataclass(kw_only=True)
class ShelfContents:
    """
    The objects the robot sees on one shelf layer.
    """

    shelf_number: int
    """
    Which shelf layer it is, counted from 1 at the top.
    """

    objects: list[LocatedObject]
    """
    The objects on the shelf layer, from left to right.
    """

    def describe(self, *, objects_said: int = 3) -> str:
        """
        :param objects_said: How many objects the sentence names at most; the others
            it only counts.
        :return: A sentence naming the objects on the shelf layer from left to right and
            where they stand, such as "Shelf 1 has a milk ja pack on the left and 2 more
            objects."
        """
        shelf = ShelfPhrase.SHELF_LAYER.format(
            shelf_number=self.shelf_number
        ).capitalize()
        if not self.objects:
            return f"{shelf} is empty."
        enumeration = LocatedObject.join_descriptions(
            located_objects=self.objects[:objects_said],
            unnamed_object_count=max(len(self.objects) - objects_said, 0),
        )
        return f"{shelf} has {enumeration}."
