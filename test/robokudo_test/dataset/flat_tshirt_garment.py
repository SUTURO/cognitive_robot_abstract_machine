"""
A small T-shirt mesh lying flat, shaped and stored like a FoldNet T-shirt, for testing
the synthetic keypoint dataset without downloading FoldNet.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import numpy.typing as npt
import trimesh
from matplotlib.path import Path as Polygon
from PIL import Image
from scipy.spatial import Delaunay

from robokudo.datasets.tshirt_keypoints.garment import (
    FoldNetGarmentFile,
    FoldNetInformationKey,
    FoldNetKeypoint,
    GarmentMesh,
)
from semantic_digital_twin.world_description.cloth import TShirtKeypoint

# %% the garment


@dataclass(kw_only=True)
class FlatTShirtGarment:
    """
    A T-shirt whose outline runs through its keypoints in the order of
    :class:`TShirtKeypoint`, its edge on the table and its inside raised by its
    thickness, as the two layers of a FoldNet T-shirt are.
    """

    outline: dict[TShirtKeypoint, tuple[float, float]] = field(
        default_factory=lambda: {
            TShirtKeypoint.SHOULDER_LEFT: (-0.18, 0.30),
            TShirtKeypoint.NECK_LEFT: (-0.07, 0.33),
            TShirtKeypoint.NECK_RIGHT: (0.07, 0.33),
            TShirtKeypoint.SHOULDER_RIGHT: (0.18, 0.30),
            TShirtKeypoint.SLEEVE_RIGHT_TOP: (0.33, 0.20),
            TShirtKeypoint.SLEEVE_RIGHT_BOTTOM: (0.27, 0.10),
            TShirtKeypoint.ARMPIT_RIGHT: (0.20, 0.14),
            TShirtKeypoint.WAIST_RIGHT: (0.20, -0.30),
            TShirtKeypoint.WAIST_LEFT: (-0.20, -0.30),
            TShirtKeypoint.ARMPIT_LEFT: (-0.20, 0.14),
            TShirtKeypoint.SLEEVE_LEFT_BOTTOM: (-0.27, 0.10),
            TShirtKeypoint.SLEEVE_LEFT_TOP: (-0.33, 0.20),
        }
    )
    """
    The (x, y) position of each keypoint, in metres.
    """

    grid_spacing: float = 0.02
    """
    The spacing of the vertices inside the outline, in metres.
    """

    thickness: float = 0.004
    """
    How high the inside of the shirt lies above its edge, in metres.
    """

    def garment(self) -> GarmentMesh:
        """
        :return: The T-shirt, one vertex at each keypoint and no vertex outside its
            triangles.
        """
        corners = np.array([self.outline[keypoint] for keypoint in TShirtKeypoint])
        polygon = Polygon(corners)
        minimum, maximum = corners.min(axis=0), corners.max(axis=0)
        grid = np.stack(
            np.meshgrid(
                np.arange(minimum[0], maximum[0], self.grid_spacing),
                np.arange(minimum[1], maximum[1], self.grid_spacing),
            ),
            axis=-1,
        ).reshape(-1, 2)
        inside = grid[polygon.contains_points(grid, radius=self.grid_spacing / 2)]
        edges = np.vstack(
            [
                start + np.outer(np.arange(1, count) / count, end - start)
                for start, end in zip(corners, np.roll(corners, -1, axis=0))
                for count in [
                    int(np.ceil(np.linalg.norm(end - start) / self.grid_spacing))
                ]
            ]
        )
        horizontal = np.vstack([corners, edges, inside])
        triangles = Delaunay(horizontal).simplices
        centroids = horizontal[triangles].mean(axis=1)
        heights = np.r_[
            np.zeros(len(corners) + len(edges)), np.full(len(inside), self.thickness)
        ]
        faces = triangles[polygon.contains_points(centroids)]
        used, faces = np.unique(faces, return_inverse=True)
        return GarmentMesh(
            vertices=np.column_stack([horizontal, heights])[used],
            faces=faces.reshape(-1, 3).astype(np.int64),
            texture_coordinates=((horizontal - minimum) / (maximum - minimum))[used],
            keypoint_vertices={
                keypoint: [int(np.searchsorted(used, index))]
                for index, keypoint in enumerate(TShirtKeypoint)
            },
        )

    def write_foldnet_directory(self, *, directory: Path) -> Path:
        """
        :param directory: An empty directory.
        :return: The directory, now holding the T-shirt as a FoldNet garment directory.
        """
        garment = self.garment()
        mesh = trimesh.Trimesh(
            vertices=garment.vertices,
            faces=garment.faces,
            visual=trimesh.visual.TextureVisuals(
                uv=garment.texture_coordinates,
                image=Image.new("RGB", (4, 4), color="white"),
            ),
            process=False,
        )
        text, textures = trimesh.exchange.obj.export_obj(
            mesh, include_texture=True, return_texture=True
        )
        (directory / FoldNetGarmentFile.MESH).write_text(text)
        for file_name, content in textures.items():
            (directory / file_name).write_bytes(content)
        (directory / FoldNetGarmentFile.INFORMATION).write_text(
            json.dumps(
                {
                    FoldNetInformationKey.TRIANGULATION: {
                        FoldNetInformationKey.KEYPOINT_INDICES: {
                            keypoint.value: garment.keypoint_vertices[
                                keypoint.tshirt_keypoint
                            ]
                            for keypoint in FoldNetKeypoint
                        }
                    }
                }
            )
        )
        return directory

    def position(self, *, keypoint: TShirtKeypoint) -> npt.NDArray[np.float64]:
        """
        :param keypoint: One of the shirt's keypoints.
        :return: The keypoint's (x, y, z) position on the table, before any fold.
        """
        return np.array([*self.outline[keypoint], 0.0])
