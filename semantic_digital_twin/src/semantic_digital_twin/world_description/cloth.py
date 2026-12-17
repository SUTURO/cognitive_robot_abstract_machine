"""
Cloth a physical simulation deforms, and the garment meshes it is made from.

A physics engine reads a :class:`ClothSheet` off the world as a simulator property; the
world's kinematic structure holds no cloth.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum
from functools import cached_property
from pathlib import Path

import trimesh

from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix
from semantic_digital_twin.adapters.package_resolver import PackageUriResolver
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

    edge_damping: float = 0.1
    """
    How strongly the edges of the sheet damp their stretching.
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


class GarmentFile(StrEnum):
    """
    The garments in the ``iai_objects`` package of iai_maps, each a mesh of its panels
    lying flat as the garment was designed, the panels sharing the vertices of their
    seams.
    """

    T_SHIRT = "package://iai_objects/objects/t_shirt/t_shirt.obj"
    """
    A short-sleeved T-shirt of two layers and 500 vertices, open at the hem, the neck
    and the cuffs, with its neckline at the origin, its hem along the x-axis and its
    sleeves along the y-axis. It is RGBench's green T-shirt, remeshed, see the
    ``ATTRIBUTION.md`` next to it.
    """

    @property
    def path(self) -> Path:
        """
        The file of the garment on this machine.

        :raises PackageResolutionError: If the ``iai_objects`` package is not installed.
        """
        return Path(PackageUriResolver().resolve(self.value))

    def create_surface(
        self, *, world_T_garment: HomogeneousTransformationMatrix
    ) -> Mesh:
        """
        :param world_T_garment: Where the garment lies.
        :return: The garment as one sheet of triangles, placed in the world frame.
        """
        return Mesh(filename=str(self.path), origin=world_T_garment)
