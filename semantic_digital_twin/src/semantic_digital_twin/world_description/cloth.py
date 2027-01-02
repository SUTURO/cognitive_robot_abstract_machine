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
from typing_extensions import TYPE_CHECKING

from krrood_image.color import Color
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.adapters.package_resolver import PackageUriResolver
from semantic_digital_twin.mixin import SimulatorAdditionalProperty
from semantic_digital_twin.semantic_annotations.qualities.quality import (
    MaterialElasticity,
    PhysicalThickness,
)
from semantic_digital_twin.world_description.geometry import Mesh

if TYPE_CHECKING:
    from semantic_digital_twin.world import World

# %% cloth sheets


@dataclass(kw_only=True)
class ClothSheet(SimulatorAdditionalProperty):
    """
    A piece of cloth a physical simulation deforms: a sheet of triangles whose edges
    keep their length, which bends elastically and collides with what is around it.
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

    elasticity: MaterialElasticity = field(
        default_factory=lambda: MaterialElasticity.cotton
    )
    """
    How stiffly the cloth's material resists bending.
    """

    thickness: PhysicalThickness = field(
        default_factory=lambda: PhysicalThickness.cotton
    )
    """
    How thick the cloth is, which its bending stiffness grows with.
    """

    edge_damping: float = 0.1
    """
    How strongly the edges of the sheet damp their stretching.

    .. note:: MuJoCo's ``discrete`` integrator simulates only cloth without it.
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

    @property
    def bending_rigidity(self) -> float:
        """
        How strongly the cloth resists being bent, in newton metres: that of a solid
        plate of its material and thickness.
        """
        poissons_ratio = (
            self.elasticity.poissons_ratio.center()
            if self.elasticity.poissons_ratio is not None
            else 0.0
        )
        return (
            self.elasticity.youngs_modulus.center()
            * self.thickness.value.center() ** 3
            / (12 * (1 - poissons_ratio**2))
        )

    @classmethod
    def find_in_world(cls, *, world: World) -> list[ClothSheet]:
        """
        :param world: The world to look through.
        :return: The cloth sheets the world holds itself and those its semantic
            annotations carry.
        """
        return [
            *world.get_simulator_properties_of_type(property_type=cls),
            *(
                cloth
                for annotation in world.semantic_annotations
                for cloth in annotation.get_simulator_properties_of_type(
                    property_type=cls
                )
            ),
        ]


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
    sleeves along the y-axis.

    It is RGBench's green T-shirt, remeshed, see the ``ATTRIBUTION.md`` next to it.
    """

    @property
    def path(self) -> Path:
        """
        The file of the garment on this machine.

        :raises PackageResolutionError: If the ``iai_objects`` package is not installed.
        """
        return Path(PackageUriResolver().resolve(uri=self.value))

    def create_surface(
        self, *, world_T_garment: HomogeneousTransformationMatrix3Dimensional
    ) -> Mesh:
        """
        :param world_T_garment: Where the garment lies.
        :return: The garment as one sheet of triangles, placed in the world frame.
        """
        return Mesh(filename=str(self.path), origin=world_T_garment)
