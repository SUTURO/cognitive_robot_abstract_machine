"""
The straight edges of a cloth lying on a surface, and where a gripper takes them.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import numpy.typing as npt
from krrood_spatial_math.spatial_types import Point3Dimensional, Vector3Dimensional
from scipy.spatial.transform import Rotation

from robokudo.types.core import Annotation

# %% one edge


@dataclass(kw_only=True)
class ClothEdge:
    """
    A straight stretch of the outline of a cloth lying on a surface.
    """

    start: Point3Dimensional
    """
    The edge's one end, on the surface.
    """

    end: Point3Dimensional
    """
    The edge's other end, on the surface.
    """

    outward: Vector3Dimensional
    """
    The direction of unit length along the surface, square to the edge, off the cloth.
    """

    grasp_point: Point3Dimensional
    """
    The point of the edge level with the middle of the cloth, on the surface.

    The cloth turns least when it is pulled there.
    """

    thickness: float
    """
    How high above the surface the cloth stands just inside the edge, in metres.

    A folded edge is thicker than a hem.
    """

    is_hidden: bool
    """
    Whether something in front of the cloth ends the view there, so that the cloth may
    reach farther than the edge.
    """

    @property
    def length(self) -> float:
        """
        The length of the edge, in metres.
        """
        return float(np.linalg.norm(self.end.to_np() - self.start.to_np()))

    def approach_rotation(self) -> Rotation:
        """
        :return: The rotation of a gripper that takes a horizontal edge from outside:
            its x-axis points square to the edge into the cloth and its z-axis up.
        """
        inward = -self.outward.to_np()[:3]
        up = np.array([0.0, 0.0, 1.0])
        return Rotation.from_matrix(np.column_stack([inward, np.cross(up, inward), up]))

    def reach(self, *, direction: Vector3Dimensional) -> float:
        """
        :param direction: A direction of unit length in the frame of the edge.
        :return: How far the middle of the edge lies in that direction, in metres.
        """
        middle = (self.start.to_np()[:3] + self.end.to_np()[:3]) / 2
        return float(middle @ direction.to_np()[:3])


# %% what one frame shows


@dataclass(kw_only=True)
class ClothEdgeAnnotation(Annotation):
    """
    The straight edges found around a cloth in one frame, in the order of its outline.
    """

    edges: list[ClothEdge] = field(default_factory=list)
    """
    The edges found, the hidden ones included.
    """

    outline: npt.NDArray[np.float64] = field(default_factory=lambda: np.empty((0, 3)))
    """
    The points of the cloth's whole visible outline on the surface, one (x, y, z) in the
    frame of the edges per row.
    """

    hidden_outline: npt.NDArray[np.float64] = field(
        default_factory=lambda: np.empty((0, 3))
    )
    """
    The points of the cloth where something in front of it ends the view, one (x, y, z)
    in the frame of the edges per row.
    """

    def outermost_edge(
        self,
        *,
        direction: Vector3Dimensional,
        largest_turn: float = np.pi / 4,
        tolerance: float = 0.012,
        largest_overhang: float = 0.03,
    ) -> ClothEdge | None:
        """
        :param direction: The horizontal direction of unit length the edge is to face.
        :param largest_turn: How far the edge may be turned from there, in radians.
        :param tolerance: How far the cloth's outline strays from an edge, in metres.
        :param largest_overhang: How far the cloth may reach beyond the edge, in metres.
        :return: The edge lying farthest in that direction, or ``None`` if no edge faces
            there or the cloth reaches farther, or may do so out of view.
        """
        facing = [
            edge
            for edge in self.edges
            if edge.outward.to_np()[:3] @ direction.to_np()[:3] >= np.cos(largest_turn)
        ]
        if len(facing) == 0:
            return None
        outermost = max(facing, key=lambda edge: edge.reach(direction=direction))
        hidden_reach, visible_reach = (
            (points @ direction.to_np()[:3]).max(initial=-np.inf)
            for points in (self.hidden_outline, self.outline)
        )
        farthest_end = max(
            float(end.to_np()[:3] @ direction.to_np()[:3])
            for end in (outermost.start, outermost.end)
        )
        if (
            outermost.is_hidden
            or hidden_reach > outermost.reach(direction=direction) - tolerance
            or visible_reach > farthest_end + largest_overhang
        ):
            return None
        return outermost
