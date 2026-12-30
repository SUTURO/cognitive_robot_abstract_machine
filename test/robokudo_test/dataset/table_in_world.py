"""
A square table standing in the semantic digital twin, with its top at the height of the
world's origin.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import Table
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.semantic_annotations import (
    SemanticAnnotationWithRootSpecification,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.geometry import Box, Scale
from semantic_digital_twin.world_description.shape_collection import ShapeCollection

# %% the table


@dataclass(kw_only=True)
class SquareTableInWorld:
    """
    A square table top, axis-aligned with the world, whose upper face lies in the
    world's xy-plane.
    """

    center_x: float
    """
    The world x-coordinate of the table top's center, in metres.
    """

    center_y: float
    """
    The world y-coordinate of the table top's center, in metres.
    """

    edge_length: float
    """
    The length of each edge of the table top, in metres.
    """

    thickness: float = 0.05
    """
    How far the table top reaches down from its upper face, in metres.
    """

    def spawn(self, *, world: World) -> Table:
        """
        :param world: The world to put the table in.
        :return: The table, added to the world as a :class:`Table` rooted in a body
            whose collision shape is the table top.
        """
        specification = SemanticAnnotationWithRootSpecification(
            name="table",
            semantic_annotation_type=Table,
            root_specification=BodySpecification(
                name=None,
                shapes=ShapeCollection(
                    shapes=[
                        Box(
                            scale=Scale(
                                x=self.edge_length, y=self.edge_length, z=self.thickness
                            )
                        )
                    ]
                ),
            ),
        )
        with world.modify_world():
            return specification.spawn(
                world=world,
                parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    x=self.center_x, y=self.center_y, z=-self.thickness / 2
                ),
            )
