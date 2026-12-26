"""
Finds the straight edges of a cloth from where its visible points lie on a surface.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np
import numpy.typing as npt

# %% an edge on the surface


@dataclass(kw_only=True)
class SurfaceEdge:
    """
    A straight stretch of a cloth's outline, in the plane of the surface it lies on.
    """

    start: npt.NDArray[np.float64]
    """
    The (x, y) of the edge's one end, in metres.
    """

    end: npt.NDArray[np.float64]
    """
    The (x, y) of the edge's other end, in metres.
    """

    outward: npt.NDArray[np.float64]
    """
    The (x, y) direction of unit length square to the edge, off the cloth.
    """

    grasp_point: npt.NDArray[np.float64]
    """
    The (x, y) of the point of the edge level with the middle of the cloth, in metres.
    """

    thickness: float
    """
    How high the cloth stands just inside the edge, in metres.
    """

    is_hidden: bool
    """
    Whether something in front of the cloth ends the view there.
    """


@dataclass(kw_only=True)
class SurfaceOutline:
    """
    The outline of a cloth in the plane of the surface it lies on, and the straight
    edges it is made of.
    """

    points: npt.NDArray[np.float64] = field(default_factory=lambda: np.empty((0, 2)))
    """
    The (x, y) of the points of the outline in order, in metres.
    """

    edges: list[SurfaceEdge] = field(default_factory=list)
    """
    The straight edges, in the order of the outline.
    """


# %% the map of the surface


@dataclass(kw_only=True)
class ClothHeightMap:
    """
    The heights of a cloth over a grid of square cells on the surface it lies on.
    """

    heights: npt.NDArray[np.float64]
    """
    The greatest height seen in each cell, in metres, ``NaN`` where no cloth was seen.
    """

    origin: npt.NDArray[np.float64]
    """
    The (x, y) of the corner of the first cell, in metres.
    """

    cell_size: float
    """
    The side length of a cell, in metres.
    """

    @classmethod
    def from_points(
        cls, *, points: npt.NDArray[np.float64], cell_size: float, margin: float
    ) -> ClothHeightMap:
        """
        :param points: The (x, y, height) of points of the cloth, one per row.
        :param cell_size: The side length of a cell, in metres.
        :param margin: How far the map reaches beyond the points, in metres.
        :return: The map of the points.
        """
        origin = points[:, :2].min(axis=0) - margin
        cells = ((points[:, :2] - origin) / cell_size).astype(int)
        columns, rows = cells.max(axis=0) + 1 + int(margin / cell_size)
        heights = np.full((rows, columns), np.nan)
        lowest_first = np.argsort(points[:, 2])
        heights[cells[lowest_first, 1], cells[lowest_first, 0]] = points[
            lowest_first, 2
        ]
        return cls(heights=heights, origin=origin, cell_size=cell_size)

    def surface_position(
        self, *, cells: npt.NDArray[np.float64]
    ) -> npt.NDArray[np.float64]:
        """
        :param cells: The (column, row) of cells, which need not be whole numbers.
        :return: The (x, y) of the middle of each of the cells, in metres.
        """
        return (cells + 0.5) * self.cell_size + self.origin

    def outline(self, *, largest_gap: float) -> npt.NDArray[np.int32]:
        """
        :param largest_gap: The width up to which gaps in the cloth are closed.
        :return: The outline of the largest piece of cloth in cells, as OpenCV traces a
            contour.
        """
        kernel_size = 2 * int(largest_gap / self.cell_size / 2) + 1
        covered = cv2.morphologyEx(
            (~np.isnan(self.heights)).astype(np.uint8),
            cv2.MORPH_CLOSE,
            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size)),
        )
        contours, _ = cv2.findContours(
            covered, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE
        )
        return max(contours, key=cv2.contourArea)


# %% finding the edges


@dataclass(kw_only=True)
class ClothEdgeFinder:
    """
    Traces the outline of a cloth on the surface it lies on and splits it into straight
    edges.
    """

    cell_size: float = 0.003
    """
    The side length of the cells the outline is traced on, in metres.
    """

    largest_gap: float = 0.015
    """
    The width up to which gaps in the cloth, which the camera cannot look into, are
    closed, in metres.

    The visible points have to lie well closer together than this.
    """

    straightness: float = 0.012
    """
    How far the outline may stray from a straight edge, in metres.
    """

    shortest_edge: float = 0.05
    """
    The length from which on an edge is kept, in metres.
    """

    measuring_distance: float = 0.015
    """
    How far inside an edge its thickness is measured, in metres.
    """

    hidden_share: float = 0.3
    """
    The share of an edge's length that has to be hidden for the edge to count as hidden.
    """

    def find_edges(
        self,
        *,
        points: npt.NDArray[np.float64],
        hidden_outline: npt.NDArray[np.float64],
    ) -> SurfaceOutline:
        """
        :param points: The (x, y, height) of the visible points of a cloth, one per row.
        :param hidden_outline: The (x, y, height) of those where something in front of
            the cloth ends the view.
        :return: The outline of the cloth's largest piece with its straight edges.
        """
        if len(points) == 0:
            return SurfaceOutline()
        height_map = ClothHeightMap.from_points(
            points=points, cell_size=self.cell_size, margin=4 * self.largest_gap
        )
        outline = height_map.outline(largest_gap=self.largest_gap)
        moments = cv2.moments(outline)
        if moments["m00"] == 0:
            return SurfaceOutline()
        middle = np.array([moments["m10"], moments["m01"]]) / moments["m00"]
        corners = cv2.approxPolyDP(outline, self.straightness / self.cell_size, True)[
            :, 0
        ].astype(np.float64)
        edges = [
            self.measured_edge(
                start=start,
                end=end,
                middle=middle,
                outline=outline,
                height_map=height_map,
                hidden_outline=hidden_outline[:, :2],
            )
            for start, end in zip(corners, np.roll(corners, -1, axis=0))
            if np.linalg.norm(end - start) * self.cell_size >= self.shortest_edge
        ]
        return SurfaceOutline(
            points=height_map.surface_position(cells=outline[:, 0]), edges=edges
        )

    def measured_edge(
        self,
        *,
        start: npt.NDArray[np.float64],
        end: npt.NDArray[np.float64],
        middle: npt.NDArray[np.float64],
        outline: npt.NDArray[np.int32],
        height_map: ClothHeightMap,
        hidden_outline: npt.NDArray[np.float64],
    ) -> SurfaceEdge:
        """
        :param start: The cell of the edge's one end.
        :param end: The cell of the edge's other end.
        :param middle: The cell of the middle of the cloth.
        :param outline: The cloth's outline, in cells.
        :param height_map: The map the cells belong to.
        :param hidden_outline: The (x, y) of the hidden points of the outline, in metres.
        :return: The edge between the two ends.
        """
        length = float(np.linalg.norm(end - start))
        along = (end - start) / length
        outward = np.array([along[1], -along[0]])
        beside = (start + end) / 2 + self.largest_gap / self.cell_size * outward
        if cv2.pointPolygonTest(outline, tuple(beside.tolist()), False) > 0:
            outward = -outward
        samples = start + np.linspace(0.1, 0.9, 25)[:, np.newaxis] * (end - start)
        columns, rows = (
            (samples - outward * self.measuring_distance / self.cell_size)
            .round()
            .astype(int)
            .T
        )
        heights = height_map.heights[rows, columns]
        heights = heights[~np.isnan(heights)]
        distances_to_hidden = np.linalg.norm(
            height_map.surface_position(cells=samples)[:, np.newaxis] - hidden_outline,
            axis=2,
        ).min(axis=1, initial=np.inf)
        return SurfaceEdge(
            start=height_map.surface_position(cells=start),
            end=height_map.surface_position(cells=end),
            outward=outward,
            grasp_point=height_map.surface_position(
                cells=start + np.clip((middle - start) @ along, 0.0, length) * along
            ),
            thickness=float(np.median(heights)) if len(heights) > 0 else 0.0,
            is_hidden=bool(
                (distances_to_hidden < self.straightness).mean() >= self.hidden_share
            ),
        )
