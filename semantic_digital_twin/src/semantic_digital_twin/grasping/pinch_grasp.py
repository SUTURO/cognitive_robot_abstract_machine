"""
Grasps of objects whose shape does not say where to take hold of them, such as cloth, by
a pinch on a place of their surface that is known otherwise.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from typing_extensions import TYPE_CHECKING

from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.exceptions import GraspNotOnObjectError
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.grasping.object_relative_grasp import ObjectRelativeGrasp

if TYPE_CHECKING:
    from semantic_digital_twin.semantic_annotations.mixins import IsGraspable

# %% grasps at a known place of the surface


@dataclass(kw_only=True)
class PinchGrasp(ObjectRelativeGrasp):
    """
    A grasp that pinches an object at its :meth:`~IsGraspable.pinched_surface_pose`,
    approaching and closing as that pose says.
    """

    depth: float
    """
    How far past the surface, along the approach, the fingers close, in metres.
    """

    turned_about_approach: bool
    """
    Whether the grasp is turned half a turn about its approach, closing along the same
    line from the other side, which a gripper with two equal fingers takes alike.
    """

    def reaches_surface_of(self, *, graspable: IsGraspable) -> bool:
        """
        :return: Whether it is known where to pinch the object.
        """
        return graspable.pinched_surface_pose() is not None

    def grasp_candidate(self, *, graspable: IsGraspable) -> GraspCandidate:
        if not self.reaches_surface_of(graspable=graspable):
            raise GraspNotOnObjectError(grasp=self, graspable=graspable)
        root_T_surface = graspable.pinched_surface_pose().to_coordinate_change()
        surface_T_grasp = HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=self.depth, roll=math.pi if self.turned_about_approach else 0.0
        )
        return GraspCandidate(
            graspable=graspable, grasp_pose=(root_T_surface @ surface_T_grasp).pose
        )
