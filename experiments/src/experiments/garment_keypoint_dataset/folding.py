"""
Folds a single arm makes on a garment lying on a table, and the wrinkles the cloth shows.
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field, replace
from enum import StrEnum

import numpy as np
import numpy.typing as npt
from scipy.spatial import cKDTree

from experiments.garment_keypoint_dataset.exceptions import (
    GarmentCategoryWithoutFolds,
)
from experiments.garment_keypoint_dataset.garment import (
    GarmentCategory,
    GarmentMesh,
)
from robokudo.types.tshirt_keypoints import GarmentKeypoint, Side

# %% fold lines


@dataclass(kw_only=True)
class FoldLine:
    """
    A line on the table that a garment is folded along: the part to the left of
    :attr:`direction` is turned over onto the part to its right.
    """

    point: npt.NDArray[np.float64]
    """
    An (x, y) point on the line, in metres.
    """

    direction: npt.NDArray[np.float64]
    """
    The (x, y) direction of the line, scaled to length 1 on creation.
    """

    def __post_init__(self) -> None:
        """
        Scale the direction to unit length.
        """
        self.direction = self.direction / np.linalg.norm(self.direction)

    def signed_distances(
        self, *, points: npt.NDArray[np.float64]
    ) -> npt.NDArray[np.float64]:
        """
        :param points: (x, y) points, one per row.
        :return: The distance of each point from the line, positive on the side that is
            folded over.
        """
        offsets = points - self.point
        return self.direction[0] * offsets[:, 1] - self.direction[1] * offsets[:, 0]

    def mirror(self, *, points: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
        """
        :param points: (x, y) points, one per row.
        :return: The points mirrored across the line.
        """
        normal = np.array([-self.direction[1], self.direction[0]])
        return points - 2.0 * np.outer(self.signed_distances(points=points), normal)

    def facing(self, *, point: npt.NDArray[np.float64]) -> FoldLine:
        """
        :param point: An (x, y) point off the line.
        :return: This line, directed so that the point lies on the side folded over.
        """
        if self.signed_distances(points=point[None, :])[0] >= 0.0:
            return self
        return FoldLine(point=self.point, direction=-self.direction)

    def turned(self, *, angle: float) -> FoldLine:
        """
        :param angle: An angle in radians, counter-clockwise.
        :return: This line turned by the angle about :attr:`point`.
        """
        cosine, sine = math.cos(angle), math.sin(angle)
        return FoldLine(
            point=self.point,
            direction=np.array([[cosine, -sine], [sine, cosine]]) @ self.direction,
        )


# %% folds


class OneArmFoldKind(StrEnum):
    """
    The kinds of fold one arm makes by taking a garment at its edge and laying that
    edge down across the garment.
    """

    SLEEVE_IN = "sleeve_in"
    """
    A sleeve is laid onto the body along the line from shoulder to armpit.
    """

    SIDE_IN = "side_in"
    """
    One side of the body, with its sleeve, is laid onto the other along a line parallel
    to the shirt's length.
    """

    BOTTOM_UP = "bottom_up"
    """
    The bottom of the garment is laid towards its top along a line across it.
    """

    HALF_SIDEWAYS = "half_sideways"
    """
    One half of the garment is laid onto the other along its middle line.
    """

    CORNER_IN = "corner_in"
    """
    A bottom corner is laid onto the body along a diagonal line.
    """

    TOP_DOWN = "top_down"
    """
    The top of the garment is laid towards its bottom along a line across it.
    """


@dataclass(kw_only=True)
class GarmentFold:
    """
    One fold of a garment along a line, which turns the part on one side over and lays
    it on top of the cloth it lands on.
    """

    kind: OneArmFoldKind
    """
    The kind of fold.
    """

    side: Side
    """
    The side of the garment the fold takes; a fold across the garment ignores it.
    """

    line: FoldLine
    """
    The line the garment is folded along.
    """

    layer_gap: float = 0.002
    """
    How far above the cloth it lands on the turned-over part lies, in metres.
    """

    landing_radius: float = 0.02
    """
    How far, in metres, cloth may lie from a turned-over point horizontally to count as
    lying beneath it.
    """

    turn_angle: float = math.pi
    """
    How far the flap is turned about the line, in radians: :math:`\\pi` lays it flat on
    the cloth, a smaller angle leaves it leaning up from the line.
    """

    flap_drift: npt.NDArray[np.float64] = field(default_factory=lambda: np.zeros(2))
    """
    The (x, y) shift, in metres, of the flap's cloth farthest from the line; cloth
    nearer the line shifts in proportion to its distance, so the crease stays in place.
    """

    def apply(self, *, garment: GarmentMesh) -> GarmentMesh:
        """
        :param garment: A garment lying on the table.
        :return: The garment after the fold; it is unchanged if no part of it lies on
            the side folded over.
        """
        horizontal = garment.vertices[:, :2]
        distances = self.line.signed_distances(points=horizontal)
        folded = distances > 0.0
        if not folded.any() or folded.all():
            return garment
        flap_distances = distances[folded]
        normal = np.array([-self.line.direction[1], self.line.direction[0]])
        turned = (
            horizontal[folded]
            - np.outer(flap_distances * (1.0 - math.cos(self.turn_angle)), normal)
            + np.outer(flap_distances / flap_distances.max(), self.flap_drift)
        )
        heights = garment.vertices[folded, 2]
        landing_heights = self.landing_heights(
            resting=garment.vertices[~folded], points=turned
        )
        vertices = garment.vertices.copy()
        vertices[folded, :2] = turned
        vertices[folded, 2] = (
            landing_heights
            + self.layer_gap
            + (heights.max() - heights)
            + flap_distances * math.sin(self.turn_angle)
        )
        return replace(garment, vertices=vertices)

    def landing_heights(
        self,
        *,
        resting: npt.NDArray[np.float64],
        points: npt.NDArray[np.float64],
    ) -> npt.NDArray[np.float64]:
        """
        :param resting: The (x, y, z) vertices of the cloth that stays in place.
        :param points: The (x, y) points the turned-over vertices land at.
        :return: The height of the highest resting cloth beneath each point, 0 where
            only the table is.
        """
        neighbours = cKDTree(resting[:, :2]).query_ball_point(
            points, r=self.landing_radius
        )
        return np.array(
            [resting[indices, 2].max() if indices else 0.0 for indices in neighbours]
        )


# %% choosing folds


@dataclass(kw_only=True)
class FoldSampler(ABC):
    """
    Chooses the folds a garment lying flat is given.
    """

    @abstractmethod
    def fold(
        self, *, garment: GarmentMesh, random: np.random.Generator
    ) -> FoldedGarment:
        """
        :param garment: A garment lying flat.
        :param random: The source of randomness.
        :return: The garment after the chosen folds, and the folds.
        """


@dataclass(kw_only=True)
class OneArmFoldSampler(FoldSampler):
    """
    Chooses a random sequence of one-arm folds of a T-shirt, each placed by the
    keypoints where the folds before it left them.
    """

    fold_kinds: list[OneArmFoldKind] = field(
        default_factory=lambda: [
            OneArmFoldKind.SLEEVE_IN,
            OneArmFoldKind.SIDE_IN,
            OneArmFoldKind.BOTTOM_UP,
            OneArmFoldKind.HALF_SIDEWAYS,
            OneArmFoldKind.CORNER_IN,
        ]
    )
    """
    The kinds of fold drawn from, each as likely.
    """

    maximum_folds: int = 3
    """
    The most folds a sequence has; a sequence may also have none.
    """

    maximum_line_turn: float = math.radians(10.0)
    """
    The most a fold line is turned away from the line the shirt's keypoints give, in
    radians.
    """

    sleeve_inset_range: tuple[float, float] = (0.0, 0.05)
    """
    How far towards the middle of the shirt a sleeve fold lies from the line between
    shoulder and armpit, in metres.
    """

    side_fraction_range: tuple[float, float] = (0.3, 0.8)
    """
    Where between the middle of the shirt and its armpit a side fold lies, as a
    fraction of that distance.
    """

    bottom_fraction_range: tuple[float, float] = (0.3, 1.0)
    """
    Where between the shirt's waist and its armpits a bottom fold lies, as a fraction of
    that distance.
    """

    corner_depth_range: tuple[float, float] = (0.05, 0.15)
    """
    How far from a bottom corner, towards the middle of the shirt, a corner fold lies,
    in metres.
    """

    loose_fold_probability: float = 0.0
    """
    The probability that the last fold of a sequence leaves its flap leaning up from the
    fold line instead of laying it flat.
    """

    minimum_turn_angle: float = math.radians(155.0)
    """
    The least a loose fold turns its flap about the fold line, in radians.
    """

    maximum_flap_drift: float = 0.0
    """
    The most, in metres, that a fold shifts its flap's far edge away from where turning
    it over lays it.
    """

    def fold(
        self, *, garment: GarmentMesh, random: np.random.Generator
    ) -> FoldedGarment:
        folds = []
        count = int(random.integers(0, self.maximum_folds + 1))
        for index in range(count):
            fold = self.random_fold(garment=garment, random=random)
            if index == count - 1 and self.loose_fold_probability > 0.0:
                self.loosen(fold=fold, random=random)
            garment = fold.apply(garment=garment)
            folds.append(fold)
        return FoldedGarment(garment=garment, folds=folds)

    def loosen(self, *, fold: GarmentFold, random: np.random.Generator) -> None:
        """
        Leave the fold's flap leaning up from its line, with the sampler's
        :attr:`loose_fold_probability`.

        :param fold: The last fold of a sequence; a later fold would press its flap flat.
        :param random: The source of randomness.
        """
        if random.random() < self.loose_fold_probability:
            fold.turn_angle = random.uniform(self.minimum_turn_angle, math.pi)

    def random_fold(
        self, *, garment: GarmentMesh, random: np.random.Generator
    ) -> GarmentFold:
        """
        :param garment: A T-shirt, flat or already folded.
        :param random: The source of randomness.
        :return: A fold of a random kind and side, placed by the shirt's keypoints and
            drifting as far as the sampler allows, its flap laid flat.
        """
        kind = OneArmFoldKind(random.choice(self.fold_kinds))
        side = Side(random.choice(list(Side)))
        line = self.fold_line(
            kind=kind,
            side=side,
            keypoints=ShirtKeypointPositions(garment=garment),
            random=random,
        )
        angle = random.uniform(-self.maximum_line_turn, self.maximum_line_turn)
        fold = GarmentFold(kind=kind, side=side, line=line.turned(angle=angle))
        if self.maximum_flap_drift > 0.0:
            drift_angle = random.uniform(0.0, 2.0 * math.pi)
            fold.flap_drift = random.uniform(0.0, self.maximum_flap_drift) * np.array(
                [math.cos(drift_angle), math.sin(drift_angle)]
            )
        return fold

    def fold_line(
        self,
        *,
        kind: OneArmFoldKind,
        side: Side,
        keypoints: ShirtKeypointPositions,
        random: np.random.Generator,
    ) -> FoldLine:
        """
        :param kind: The kind of fold.
        :param side: The side of the shirt the fold takes.
        :param keypoints: Where the shirt's keypoints lie.
        :param random: The source of randomness.
        :return: The line the fold lies along, directed so the part it moves is folded
            over.
        """
        shoulder, armpit, waist, sleeve = (
            keypoints.position(keypoint=keypoint.on_side(side=side))
            for keypoint in (
                GarmentKeypoint.SHOULDER_LEFT,
                GarmentKeypoint.ARMPIT_LEFT,
                GarmentKeypoint.WAIST_LEFT,
                GarmentKeypoint.SLEEVE_LEFT_TOP,
            )
        )
        middle = keypoints.middle
        across = np.array(
            [-keypoints.length_direction[1], keypoints.length_direction[0]]
        )
        if kind is OneArmFoldKind.SLEEVE_IN:
            inward = middle - armpit
            line = FoldLine(
                point=(shoulder + armpit) / 2.0
                + random.uniform(*self.sleeve_inset_range)
                * inward
                / np.linalg.norm(inward),
                direction=shoulder - armpit,
            )
            return line.facing(point=sleeve)
        if kind is OneArmFoldKind.SIDE_IN:
            line = FoldLine(
                point=middle
                + random.uniform(*self.side_fraction_range) * (armpit - middle),
                direction=keypoints.length_direction,
            )
            return line.facing(point=armpit + (armpit - middle))
        if kind is OneArmFoldKind.HALF_SIDEWAYS:
            line = FoldLine(point=middle, direction=keypoints.length_direction)
            return line.facing(point=armpit)
        if kind is OneArmFoldKind.CORNER_IN:
            inward = middle - waist
            line = FoldLine(
                point=waist
                + random.uniform(*self.corner_depth_range)
                * inward
                / np.linalg.norm(inward),
                direction=np.array([-inward[1], inward[0]]),
            )
            return line.facing(point=waist)
        line = FoldLine(
            point=keypoints.waist_middle
            + random.uniform(*self.bottom_fraction_range)
            * (keypoints.armpit_middle - keypoints.waist_middle),
            direction=across,
        )
        return line.facing(point=keypoints.waist_middle)


@dataclass(kw_only=True)
class ShirtKeypointPositions:
    """
    The horizontal positions of a T-shirt's keypoints, and the lines through the shirt
    they give.
    """

    garment: GarmentMesh
    """
    The shirt.
    """

    def position(self, *, keypoint: GarmentKeypoint) -> npt.NDArray[np.float64]:
        """
        :param keypoint: One of the shirt's keypoints.
        :return: The keypoint's (x, y) position.
        """
        return self.garment.keypoint_position(keypoint=keypoint)[:2]

    @property
    def armpit_middle(self) -> npt.NDArray[np.float64]:
        """
        The (x, y) point midway between the armpits.
        """
        return (
            self.position(keypoint=GarmentKeypoint.ARMPIT_LEFT)
            + self.position(keypoint=GarmentKeypoint.ARMPIT_RIGHT)
        ) / 2.0

    @property
    def waist_middle(self) -> npt.NDArray[np.float64]:
        """
        The (x, y) point midway between the bottom corners.
        """
        return (
            self.position(keypoint=GarmentKeypoint.WAIST_LEFT)
            + self.position(keypoint=GarmentKeypoint.WAIST_RIGHT)
        ) / 2.0

    @property
    def middle(self) -> npt.NDArray[np.float64]:
        """
        The (x, y) point midway between the armpits and the bottom corners.
        """
        return (self.armpit_middle + self.waist_middle) / 2.0

    @property
    def length_direction(self) -> npt.NDArray[np.float64]:
        """
        The (x, y) unit direction from the shirt's bottom towards its neck.
        """
        length = self.armpit_middle - self.waist_middle
        return length / np.linalg.norm(length)


@dataclass(kw_only=True)
class FoldedGarment:
    """
    A garment after a sequence of folds.
    """

    garment: GarmentMesh
    """
    The folded garment.
    """

    folds: list[GarmentFold] = field(default_factory=list)
    """
    The folds, in the order they were made.
    """


# %% the quickest fold of each garment


@dataclass(kw_only=True)
class FoldStep:
    """
    One fold of a planned sequence, before it is placed on a garment.
    """

    kind: OneArmFoldKind
    """
    The kind of fold.
    """

    side: Side = Side.LEFT
    """
    The side of the garment the fold takes when the sequence starts on the left.
    """


@dataclass(kw_only=True)
class PlannedFoldSampler(FoldSampler, ABC):
    """
    Folds a garment by a planned sequence of one-arm folds, each placed by the keypoints
    where the folds before it left them, then turned and shifted a little. The sequence
    starts on either side, as likely, and with :attr:`unfinished_probability` stops
    after a random number of folds, each as likely.
    """

    unfinished_probability: float = 0.0
    """
    The probability that the garment is shown before the sequence is finished.
    """

    maximum_line_turn: float = math.radians(4.0)
    """
    The most a fold line is turned away from its planned line, in radians.
    """

    maximum_line_shift: float = 0.01
    """
    The most a fold line is shifted away from its planned line, in metres.
    """

    @property
    @abstractmethod
    def steps(self) -> list[FoldStep]:
        """
        The folds of the sequence, in order.
        """

    @abstractmethod
    def fold_line(self, *, garment: GarmentMesh, step: FoldStep) -> FoldLine:
        """
        :param garment: The garment as the earlier folds of the sequence left it.
        :param step: The fold, its side the one it takes on this garment.
        :return: The planned line of the fold, directed so the part it moves is folded
            over.
        """

    def fold(
        self, *, garment: GarmentMesh, random: np.random.Generator
    ) -> FoldedGarment:
        starts_on_the_right = bool(random.random() < 0.5)
        count = len(self.steps)
        if random.random() < self.unfinished_probability:
            count = int(random.integers(0, count))
        folds = []
        for step in self.steps[:count]:
            side = step.side.opposite if starts_on_the_right else step.side
            line = self.fold_line(garment=garment, step=replace(step, side=side))
            normal = np.array([-line.direction[1], line.direction[0]])
            turned = line.turned(
                angle=random.uniform(-self.maximum_line_turn, self.maximum_line_turn)
            )
            fold = GarmentFold(
                kind=step.kind,
                side=side,
                line=FoldLine(
                    point=turned.point
                    + random.uniform(-self.maximum_line_shift, self.maximum_line_shift)
                    * normal,
                    direction=turned.direction,
                ),
            )
            garment = fold.apply(garment=garment)
            folds.append(fold)
        return FoldedGarment(garment=garment, folds=folds)

    @staticmethod
    def line_across_middle(
        *,
        moved_point: npt.NDArray[np.float64],
        target: npt.NDArray[np.float64],
    ) -> FoldLine:
        """
        :param moved_point: The (x, y) point the arm takes hold of.
        :param target: The (x, y) point it is laid on.
        :return: The line that lays the point on the target, folding over its side.
        """
        towards = target - moved_point
        return FoldLine(
            point=(moved_point + target) / 2.0,
            direction=np.array([-towards[1], towards[0]]),
        ).facing(point=moved_point)


@dataclass(kw_only=True)
class TrousersFoldSampler(PlannedFoldSampler):
    """
    Folds trousers in two grasps: one leg's hem is laid on the other's, then the
    stacked hems on the middle of the folded waistband.
    """

    @property
    def steps(self) -> list[FoldStep]:
        return [
            FoldStep(kind=OneArmFoldKind.HALF_SIDEWAYS),
            FoldStep(kind=OneArmFoldKind.BOTTOM_UP),
        ]

    def fold_line(self, *, garment: GarmentMesh, step: FoldStep) -> FoldLine:
        waistband = garment.keypoint_position(
            keypoint=GarmentKeypoint.WAISTBAND_MIDDLE
        )[:2]
        if step.kind is OneArmFoldKind.HALF_SIDEWAYS:
            crotch = garment.keypoint_position(keypoint=GarmentKeypoint.CROTCH)[:2]
            hem = GarmentKeypoint.HEM_LEFT_OUTER
            if step.side is Side.RIGHT:
                hem = hem.mirrored
            return FoldLine(
                point=(waistband + crotch) / 2.0, direction=waistband - crotch
            ).facing(point=garment.keypoint_position(keypoint=hem)[:2])
        hems = np.mean(
            [
                garment.keypoint_position(keypoint=keypoint)[:2]
                for keypoint in (
                    GarmentKeypoint.HEM_LEFT_OUTER,
                    GarmentKeypoint.HEM_LEFT_INNER,
                    GarmentKeypoint.HEM_RIGHT_INNER,
                    GarmentKeypoint.HEM_RIGHT_OUTER,
                )
            ],
            axis=0,
        )
        waistband_ends = (
            garment.keypoint_position(keypoint=GarmentKeypoint.WAISTBAND_LEFT)[:2]
            + garment.keypoint_position(keypoint=GarmentKeypoint.WAISTBAND_RIGHT)[:2]
        ) / 2.0
        return self.line_across_middle(
            moved_point=hems, target=(waistband + waistband_ends) / 2.0
        )


@dataclass(kw_only=True)
class VestFoldSampler(PlannedFoldSampler):
    """
    Folds a sleeveless top in two grasps: one half is laid on the other along the
    middle line, then the hem up to the shoulders, across the top.
    """

    @property
    def steps(self) -> list[FoldStep]:
        return [
            FoldStep(kind=OneArmFoldKind.HALF_SIDEWAYS),
            FoldStep(kind=OneArmFoldKind.BOTTOM_UP),
        ]

    def fold_line(self, *, garment: GarmentMesh, step: FoldStep) -> FoldLine:
        keypoints = ShirtKeypointPositions(garment=garment)
        if step.kind is OneArmFoldKind.HALF_SIDEWAYS:
            neck = garment.keypoint_position(keypoint=GarmentKeypoint.NECK_MIDDLE)[:2]
            return FoldLine(
                point=(neck + keypoints.waist_middle) / 2.0,
                direction=neck - keypoints.waist_middle,
            ).facing(
                point=keypoints.position(
                    keypoint=GarmentKeypoint.ARMPIT_LEFT.on_side(side=step.side)
                )
            )
        shoulders = (
            keypoints.position(keypoint=GarmentKeypoint.SHOULDER_LEFT)
            + keypoints.position(keypoint=GarmentKeypoint.SHOULDER_RIGHT)
        ) / 2.0
        length = keypoints.length_direction
        return FoldLine(
            point=keypoints.waist_middle
            + np.dot(shoulders - keypoints.waist_middle, length) / 2.0 * length,
            direction=np.array([-length[1], length[0]]),
        ).facing(point=keypoints.waist_middle)


@dataclass(kw_only=True)
class HoodieFoldSampler(PlannedFoldSampler):
    """
    Folds a hooded top in three grasps: each sleeve is laid on the body along the line
    from its shoulder to its armpit, then the hood's top on the middle of the hem.
    """

    @property
    def steps(self) -> list[FoldStep]:
        return [
            FoldStep(kind=OneArmFoldKind.SLEEVE_IN, side=Side.LEFT),
            FoldStep(kind=OneArmFoldKind.SLEEVE_IN, side=Side.RIGHT),
            FoldStep(kind=OneArmFoldKind.TOP_DOWN),
        ]

    def fold_line(self, *, garment: GarmentMesh, step: FoldStep) -> FoldLine:
        keypoints = ShirtKeypointPositions(garment=garment)
        if step.kind is OneArmFoldKind.SLEEVE_IN:
            shoulder, armpit, sleeve = (
                keypoints.position(keypoint=keypoint.on_side(side=step.side))
                for keypoint in (
                    GarmentKeypoint.SHOULDER_LEFT,
                    GarmentKeypoint.ARMPIT_LEFT,
                    GarmentKeypoint.SLEEVE_LEFT_TOP,
                )
            )
            return FoldLine(
                point=(shoulder + armpit) / 2.0, direction=shoulder - armpit
            ).facing(point=sleeve)
        return self.line_across_middle(
            moved_point=garment.keypoint_position(keypoint=GarmentKeypoint.HOOD_TOP)[
                :2
            ],
            target=keypoints.waist_middle,
        )


@dataclass(kw_only=True)
class FoldSamplerByCategory(FoldSampler):
    """
    Folds each garment with the sampler given for its category.
    """

    samplers: dict[GarmentCategory, FoldSampler]
    """
    The sampler of each category.
    """

    def fold(
        self, *, garment: GarmentMesh, random: np.random.Generator
    ) -> FoldedGarment:
        if garment.category not in self.samplers:
            raise GarmentCategoryWithoutFolds(category=garment.category)
        return self.samplers[garment.category].fold(garment=garment, random=random)


# %% wrinkles


@dataclass(kw_only=True)
class WrinkleField:
    """
    Smooth bumps raising cloth lying on a table, as a sum of waves across the table.
    """

    amplitudes: npt.NDArray[np.float64]
    """
    The height of each wave from trough to crest, in metres.
    """

    wave_vectors: npt.NDArray[np.float64]
    """
    The (x, y) wave vector of each wave, in radians per metre, one per row.
    """

    phases: npt.NDArray[np.float64]
    """
    The phase of each wave, in radians.
    """

    @classmethod
    def random(
        cls,
        *,
        random: np.random.Generator,
        wave_count: int = 4,
        maximum_height: float = 0.008,
        wavelength_range: tuple[float, float] = (0.05, 0.25),
    ) -> WrinkleField:
        """
        :param random: The source of randomness.
        :param wave_count: How many waves make up the field.
        :param maximum_height: The most the field raises the cloth, in metres.
        :param wavelength_range: The shortest and longest wavelength, in metres.
        :return: A field of waves with random heights, wavelengths, directions and
            phases.
        """
        angles = random.uniform(0.0, 2.0 * math.pi, wave_count)
        wavelengths = random.uniform(*wavelength_range, wave_count)
        weights = random.dirichlet(np.ones(wave_count))
        return cls(
            amplitudes=maximum_height * random.uniform(0.0, 1.0) * weights,
            wave_vectors=np.column_stack([np.cos(angles), np.sin(angles)])
            * (2.0 * math.pi / wavelengths)[:, None],
            phases=random.uniform(0.0, 2.0 * math.pi, wave_count),
        )

    def heights(self, *, points: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
        """
        :param points: (x, y) points on the table, one per row.
        :return: How far the field raises the cloth at each point, at least 0.
        """
        waves = np.sin(points @ self.wave_vectors.T + self.phases)
        return ((1.0 + waves) / 2.0) @ self.amplitudes

    def wrinkle(self, *, garment: GarmentMesh) -> GarmentMesh:
        """
        :param garment: A garment lying on the table.
        :return: The garment raised by the field, every layer at a point by as much, so
            that the layers keep their order.
        """
        vertices = garment.vertices.copy()
        vertices[:, 2] += self.heights(points=vertices[:, :2])
        return replace(garment, vertices=vertices)


# %% outlines pulled out of shape


@dataclass(kw_only=True)
class OutlineDistortion:
    """
    A smooth shift of cloth across the table, as a sum of waves, that pulls a garment's
    outline out of its sewn shape the way a garment dropped on a table lies.
    """

    shifts: npt.NDArray[np.float64]
    """
    The largest (x, y) shift of each wave, in metres, one per row.
    """

    wave_vectors: npt.NDArray[np.float64]
    """
    The (x, y) wave vector of each wave, in radians per metre, one per row.
    """

    phases: npt.NDArray[np.float64]
    """
    The phase of each wave, in radians.
    """

    @classmethod
    def random(
        cls,
        *,
        random: np.random.Generator,
        wave_count: int = 3,
        maximum_shift: float = 0.03,
        wavelength_range: tuple[float, float] = (0.3, 0.8),
    ) -> OutlineDistortion:
        """
        :param random: The source of randomness.
        :param wave_count: How many waves make up the shift.
        :param maximum_shift: The most any point is shifted, in metres.
        :param wavelength_range: The shortest and longest wavelength, in metres; a
            wavelength above :math:`2 \\pi` times the largest shift keeps the cloth from
            being shifted over itself.
        :return: A shift of waves with random sizes, wavelengths, directions and phases.
        """
        angles = random.uniform(0.0, 2.0 * math.pi, (2, wave_count))
        wavelengths = random.uniform(*wavelength_range, wave_count)
        weights = random.dirichlet(np.ones(wave_count)) * random.uniform(0.0, 1.0)
        return cls(
            shifts=maximum_shift
            * weights[:, None]
            * np.column_stack([np.cos(angles[0]), np.sin(angles[0])]),
            wave_vectors=np.column_stack([np.cos(angles[1]), np.sin(angles[1])])
            * (2.0 * math.pi / wavelengths)[:, None],
            phases=random.uniform(0.0, 2.0 * math.pi, wave_count),
        )

    def distort(self, *, garment: GarmentMesh) -> GarmentMesh:
        """
        :param garment: A garment lying on the table.
        :return: The garment with every vertex shifted across the table, its height kept,
            so that its keypoints move with its cloth.
        """
        vertices = garment.vertices.copy()
        waves = np.sin(vertices[:, :2] @ self.wave_vectors.T + self.phases)
        vertices[:, :2] += waves @ self.shifts
        return replace(garment, vertices=vertices)
