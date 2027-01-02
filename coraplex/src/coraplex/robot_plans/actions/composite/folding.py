"""
Ways to fold a T-shirt that lies spread out, as stages of grasping points of the shirt
and laying them down elsewhere, worked out from where its landmarks lie.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np
from typing_extensions import Self

from krrood.patterns.classproperty import classproperty
from krrood_spatial_math.spatial_types import Point3Dimensional
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    TShirt,
    TShirtLandmark,
)

# %% points of a T-shirt


@dataclass(kw_only=True, frozen=True)
class GarmentPoint:
    """
    A point of a T-shirt midway between landmarks, or a landmark itself when it is given
    by one.
    """

    landmarks: tuple[TShirtLandmark, ...]
    """
    The landmarks the point lies midway between.
    """

    @classmethod
    def from_landmark(cls, *, landmark: TShirtLandmark) -> Self:
        """
        :param landmark: A landmark.
        :return: The point at the landmark.
        """
        return cls(landmarks=(landmark,))

    @classproperty
    def neck_middle(cls) -> GarmentPoint:
        """
        The middle of the neck hole, between the collar points.
        """
        return cls(landmarks=(TShirtLandmark.LEFT_COLLAR, TShirtLandmark.RIGHT_COLLAR))

    @classproperty
    def hem_middle(cls) -> GarmentPoint:
        """
        The middle of the hem, between the hem corners.
        """
        return cls(landmarks=(TShirtLandmark.LEFT_HEM, TShirtLandmark.RIGHT_HEM))

    def world_position(self, *, t_shirt: TShirt) -> Point3Dimensional:
        """
        :param t_shirt: The T-shirt the point lies on.
        :return: Where the point lies now, in the world's root frame.
        :raises LandmarkPositionUnknown: If the position of one of the landmarks the
            point lies between is not known.
        """
        world = t_shirt._world
        positions = [
            world.transform(
                spatial_object=t_shirt.landmark_position(landmark=landmark).position,
                target_frame=world.root,
            ).to_np()[:3]
            for landmark in self.landmarks
        ]
        return Point3Dimensional.from_iterable(
            data=np.mean(positions, axis=0), reference_frame=world.root
        )


# %% where a grasped point is laid


@dataclass(kw_only=True, frozen=True)
class Placement(ABC):
    """
    Where a fold move lays the point it grasped, worked out from where the landmarks of
    the T-shirt lie when the move begins.
    """

    @abstractmethod
    def target(
        self, *, t_shirt: TShirt, grasped: Point3Dimensional
    ) -> Point3Dimensional:
        """
        :param t_shirt: The T-shirt being folded.
        :param grasped: Where the grasped point lies, in the world's root frame.
        :return: Where the move lays the grasped point, in the world's root frame.
        :raises LandmarkPositionUnknown: If the position of a landmark the placement
            depends on is not known.
        """


@dataclass(kw_only=True, frozen=True)
class OntoPoint(Placement):
    """
    Lays the grasped point onto another point of the T-shirt.
    """

    point: GarmentPoint
    """
    The point the grasped point is laid onto.
    """

    def target(
        self, *, t_shirt: TShirt, grasped: Point3Dimensional
    ) -> Point3Dimensional:
        return self.point.world_position(t_shirt=t_shirt)


@dataclass(kw_only=True, frozen=True)
class OntoMidline(Placement):
    """
    Lays the grasped point onto the line midway between two points of the T-shirt, as
    the centre line lies midway between the hem corners, where it is nearest.
    """

    first: GarmentPoint
    """
    One of the points the line lies midway between.
    """

    second: GarmentPoint
    """
    The other point the line lies midway between.
    """

    def target(
        self, *, t_shirt: TShirt, grasped: Point3Dimensional
    ) -> Point3Dimensional:
        first = self.first.world_position(t_shirt=t_shirt).to_np()[:3]
        second = self.second.world_position(t_shirt=t_shirt).to_np()[:3]
        across = (second - first) / np.linalg.norm(second - first)
        point = grasped.to_np()[:3]
        laid = point - np.dot(point - (first + second) / 2.0, across) * across
        return Point3Dimensional.from_iterable(
            data=laid, reference_frame=grasped.reference_frame
        )


@dataclass(kw_only=True, frozen=True)
class AcrossLine(Placement):
    """
    Lays the grasped point where folding the T-shirt over the line through two of its
    points takes it: half a turn about the line.
    """

    start: GarmentPoint
    """
    One point of the fold line.
    """

    end: GarmentPoint
    """
    The other point of the fold line.
    """

    def target(
        self, *, t_shirt: TShirt, grasped: Point3Dimensional
    ) -> Point3Dimensional:
        start = self.start.world_position(t_shirt=t_shirt)
        end = self.end.world_position(t_shirt=t_shirt)
        nearest, _ = grasped.project_to_line(
            line_point=start, line_direction=end - start
        )
        return nearest + (nearest - grasped)


# %% stages of a folding


@dataclass(kw_only=True, frozen=True)
class FoldMove:
    """
    One gripper's part of a fold stage: grasping a point of the T-shirt and laying it
    down elsewhere.
    """

    grasped: GarmentPoint
    """
    The point the gripper grasps.
    """

    placement: Placement
    """
    Where the gripper lays the grasped point.
    """

    def target(self, *, t_shirt: TShirt) -> Point3Dimensional:
        """
        :param t_shirt: The T-shirt being folded, its landmarks where they lie before
            the move.
        :return: Where the move lays the grasped point, in the world's root frame.
        :raises LandmarkPositionUnknown: If the position of a landmark the move depends
            on is not known.
        """
        return self.placement.target(
            t_shirt=t_shirt, grasped=self.grasped.world_position(t_shirt=t_shirt)
        )


@dataclass(kw_only=True, frozen=True)
class FoldStage:
    """
    The moves made at once, one per gripper, as in the stages of a FoldNet folding
    demonstration (Chen et al., *FoldNet*, RA-L 2026).
    """

    moves: tuple[FoldMove, ...]
    """
    The moves, each worked out from where the landmarks lie when the stage begins.
    """

    @classmethod
    def from_landmarks(
        cls, *, landmarks: tuple[TShirtLandmark, ...], placement: Placement
    ) -> Self:
        """
        :param landmarks: The landmarks to grasp, one per gripper.
        :param placement: Where each of them is laid.
        :return: The stage laying each landmark as the placement says.
        """
        return cls(
            moves=tuple(
                FoldMove(
                    grasped=GarmentPoint.from_landmark(landmark=landmark),
                    placement=placement,
                )
                for landmark in landmarks
            )
        )


# %% folding styles


@dataclass(kw_only=True, frozen=True)
class FoldingStyle(ABC):
    """
    A way to fold a T-shirt that lies spread out, front or back up, as a sequence of
    stages.

    Left and right are the wearer's.
    """

    @property
    @abstractmethod
    def stages(self) -> tuple[FoldStage, ...]:
        """
        The stages of the folding, in the order they are made.
        """


@dataclass(kw_only=True, frozen=True)
class TwoFold(FoldingStyle):
    """
    The lab's fold: the top is laid down so the neck middle lies on the hem middle; then
    on each side the collar point is laid onto the neck middle and the shoulder onto the
    centre line.
    """

    @property
    def stages(self) -> tuple[FoldStage, ...]:
        return (
            FoldStage(
                moves=(
                    FoldMove(
                        grasped=GarmentPoint.neck_middle,
                        placement=OntoPoint(point=GarmentPoint.hem_middle),
                    ),
                )
            ),
            self.collar_and_shoulder_in(
                collar=TShirtLandmark.LEFT_COLLAR,
                shoulder=TShirtLandmark.LEFT_SHOULDER,
            ),
            self.collar_and_shoulder_in(
                collar=TShirtLandmark.RIGHT_COLLAR,
                shoulder=TShirtLandmark.RIGHT_SHOULDER,
            ),
        )

    @staticmethod
    def collar_and_shoulder_in(
        *, collar: TShirtLandmark, shoulder: TShirtLandmark
    ) -> FoldStage:
        """
        :param collar: The collar point of the side to fold in.
        :param shoulder: The shoulder of the side to fold in.
        :return: The stage laying the collar point onto the neck middle and the shoulder
            onto the centre line, midway between the hem corners.
        """
        return FoldStage(
            moves=(
                FoldMove(
                    grasped=GarmentPoint.from_landmark(landmark=collar),
                    placement=OntoPoint(point=GarmentPoint.neck_middle),
                ),
                FoldMove(
                    grasped=GarmentPoint.from_landmark(landmark=shoulder),
                    placement=OntoMidline(
                        first=GarmentPoint.from_landmark(
                            landmark=TShirtLandmark.LEFT_HEM
                        ),
                        second=GarmentPoint.from_landmark(
                            landmark=TShirtLandmark.RIGHT_HEM
                        ),
                    ),
                ),
            )
        )


@dataclass(kw_only=True, frozen=True)
class SleevesInFolding(FoldingStyle, ABC):
    """
    A folding that begins by folding each sleeve onto the body, as FoldNet's T-shirt
    demonstrations do.
    """

    @property
    def sleeves_in(self) -> tuple[FoldStage, FoldStage]:
        """
        The stages folding each sleeve onto the body over the line from its shoulder to
        the hem corner below, right sleeve first.
        """
        return tuple(
            FoldStage.from_landmarks(
                landmarks=(sleeve_top, sleeve_bottom),
                placement=AcrossLine(
                    start=GarmentPoint.from_landmark(landmark=shoulder),
                    end=GarmentPoint.from_landmark(landmark=hem),
                ),
            )
            for sleeve_top, sleeve_bottom, shoulder, hem in (
                (
                    TShirtLandmark.RIGHT_SLEEVE_TOP,
                    TShirtLandmark.RIGHT_SLEEVE_BOTTOM,
                    TShirtLandmark.RIGHT_SHOULDER,
                    TShirtLandmark.RIGHT_HEM,
                ),
                (
                    TShirtLandmark.LEFT_SLEEVE_TOP,
                    TShirtLandmark.LEFT_SLEEVE_BOTTOM,
                    TShirtLandmark.LEFT_SHOULDER,
                    TShirtLandmark.LEFT_HEM,
                ),
            )
        )


@dataclass(kw_only=True, frozen=True)
class SleevesInBottomUp(SleevesInFolding):
    """
    FoldNet's *T-Shirt-1*: the sleeves are folded in, then the bottom half is folded up
    onto the top.
    """

    @property
    def stages(self) -> tuple[FoldStage, ...]:
        bottom_up = AcrossLine(
            start=GarmentPoint(
                landmarks=(TShirtLandmark.RIGHT_HEM, TShirtLandmark.RIGHT_SHOULDER)
            ),
            end=GarmentPoint(
                landmarks=(TShirtLandmark.LEFT_HEM, TShirtLandmark.LEFT_SHOULDER)
            ),
        )
        return (
            *self.sleeves_in,
            FoldStage.from_landmarks(
                landmarks=(TShirtLandmark.RIGHT_HEM, TShirtLandmark.LEFT_HEM),
                placement=bottom_up,
            ),
        )


@dataclass(kw_only=True, frozen=True)
class SleevesInSideOver(SleevesInFolding):
    """
    FoldNet's *T-Shirt-2*: the sleeves are folded in, then the left half is folded over
    the centre line onto the right half.
    """

    @property
    def stages(self) -> tuple[FoldStage, ...]:
        centre_line = AcrossLine(
            start=GarmentPoint.neck_middle, end=GarmentPoint.hem_middle
        )
        return (
            *self.sleeves_in,
            FoldStage.from_landmarks(
                landmarks=(TShirtLandmark.LEFT_SHOULDER, TShirtLandmark.LEFT_HEM),
                placement=centre_line,
            ),
        )
