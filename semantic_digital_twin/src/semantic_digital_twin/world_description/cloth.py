"""
Cloth a physical simulation deforms, and the garments it is made into.

A physics engine reads a :class:`ClothSheet` off the world as a simulator property; the
world's kinematic structure holds no cloth.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum
from functools import cached_property
from importlib.resources import files
from pathlib import Path

import trimesh

from krrood.patterns.path_enumeration import PathEnumeration
from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix, Point3
from semantic_digital_twin.mixin import SimulatorAdditionalProperty
from semantic_digital_twin.world_description.geometry import Color, Mesh

# %% cloth sheets


@dataclass(kw_only=True)
class ClothElasticity:
    """
    How stiffly a cloth's material resists bending, as the elastic constants of a thin
    shell.
    """

    young_modulus: float = 3e5
    """
    Young's modulus of the material, in pascals.
    """

    poisson_ratio: float = 0.0
    """
    Poisson's ratio of the material.
    """


@dataclass(kw_only=True)
class Fabric:
    """
    A kind of cloth, with the physical values a simulation of it depends on.
    """

    elasticity: ClothElasticity
    """
    How stiffly the fabric resists bending.
    """

    thickness: float
    """
    Thickness of the fabric, in metres, which its bending stiffness grows with.
    """

    edge_damping: float
    """
    How strongly the edges of a sheet of the fabric damp their stretching.
    """


@dataclass(kw_only=True)
class Cotton(Fabric):
    """
    Cotton, with the values RGBench states for its T-shirt.
    """

    elasticity: ClothElasticity = field(
        default_factory=lambda: ClothElasticity(young_modulus=2.3e5, poisson_ratio=0.35)
    )
    """
    How stiffly cotton resists bending.
    """

    thickness: float = 3e-3
    """
    Thickness of cotton, in metres.
    """

    edge_damping: float = 0.1
    """
    How strongly the edges of a sheet of cotton damp their stretching.
    """


@dataclass(kw_only=True)
class ClothSheet(SimulatorAdditionalProperty):
    """
    A piece of cloth a physical simulation deforms: a sheet of triangles whose edges keep
    their length, which bends elastically and collides with what is around it.
    """

    name: str
    """
    The name the simulation knows the cloth by.
    """

    surface: Mesh
    """
    The cloth's triangles, whose origin places them in the world frame when the
    simulation starts.
    """

    mass: float
    """
    Mass of the whole cloth, in kilograms.
    """

    fabric: Fabric = field(default_factory=Cotton)
    """
    The kind of cloth the sheet is made of.
    """

    collision_radius: float = 5e-4
    """
    How far from its surface the cloth touches what it collides with, in metres.
    """

    color: Color = field(default_factory=Color)
    """
    The color the cloth is drawn in.
    """

    collides_with_itself: bool = False
    """
    Whether the parts of the cloth collide with each other instead of passing through
    each other.
    """

    @cached_property
    def starting_surface(self) -> trimesh.Trimesh:
        """
        :return: The cloth's triangles as they lie when the simulation starts, with their
            vertices in the world frame and its panels sewn together at their seams.
        """
        surface = self.surface.mesh.copy()
        surface.merge_vertices(merge_tex=True, merge_norm=True)
        return surface.apply_transform(self.surface.origin.to_np())


# %% garments


class GarmentFile(PathEnumeration):
    """
    The garments under the semantic_digital_twin resources, each a mesh of its panels
    lying flat as the garment was designed, the panels sharing the vertices of their
    seams.
    """

    T_SHIRT = (
        Path(files("semantic_digital_twin")).parent.parent
        / "resources"
        / "obj"
        / "t_shirt.obj"
    )
    """
    A short-sleeved T-shirt of two layers and 500 vertices, open at the hem, the neck
    and the cuffs, with its neckline at the origin, its hem along the x-axis and its
    sleeves along the y-axis. It is RGBench's green T-shirt, remeshed, see
    ``t_shirt_ATTRIBUTION.md`` next to it.
    """

    def create_surface(
        self, *, world_T_garment: HomogeneousTransformationMatrix
    ) -> Mesh:
        """
        :param world_T_garment: Where the garment lies.
        :return: The garment as one sheet of triangles, placed in the world frame.
        """
        return Mesh(filename=str(self), origin=world_T_garment)


# %% T-shirt keypoints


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
