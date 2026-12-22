"""
Small garment meshes lying flat, shaped and stored like FoldNet garments, for testing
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

from experiments.garment_keypoint_dataset.garment import (
    FoldNetGarmentFile,
    FoldNetInformationKey,
    GarmentCategory,
    GarmentMesh,
)
from robokudo.types.tshirt_keypoints import GarmentKeypoint

# %% the garment


@dataclass(kw_only=True)
class FlatGarment:
    """
    A garment whose outline runs through keypoints in the order of :attr:`outline`, its
    edge on the table and its inside raised by its thickness, as the two layers of a
    FoldNet garment are.
    """

    category: GarmentCategory
    """
    The kind of garment.
    """

    outline: dict[GarmentKeypoint, tuple[float, float]]
    """
    The (x, y) position of each keypoint on the outline, in order round it, in metres.
    """

    inside: dict[GarmentKeypoint, tuple[float, float]] = field(default_factory=dict)
    """
    The (x, y) position of each keypoint inside the outline, in metres.
    """

    grid_spacing: float = 0.02
    """
    The spacing of the vertices inside the outline, in metres.
    """

    thickness: float = 0.004
    """
    How high the inside of the garment lies above its edge, in metres.
    """

    def garment(self) -> GarmentMesh:
        """
        :return: The garment, one vertex at each keypoint and no vertex outside its
            triangles.
        """
        corners = np.array(list(self.outline.values()))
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
        centre_points = np.array(list(self.inside.values())).reshape(-1, 2)
        inside = inside[
            np.linalg.norm(inside[:, None] - centre_points[None], axis=-1).min(
                axis=1, initial=np.inf
            )
            > self.grid_spacing / 4
        ]
        horizontal = np.vstack([corners, centre_points, edges, inside])
        triangles = Delaunay(horizontal).simplices
        centroids = horizontal[triangles].mean(axis=1)
        heights = np.r_[
            np.zeros(len(corners) + len(centre_points) + len(edges)),
            np.full(len(inside), self.thickness),
        ]
        faces = triangles[polygon.contains_points(centroids)]
        used, faces = np.unique(faces, return_inverse=True)
        return GarmentMesh(
            category=self.category,
            vertices=np.column_stack([horizontal, heights])[used],
            faces=faces.reshape(-1, 3).astype(np.int64),
            texture_coordinates=((horizontal - minimum) / (maximum - minimum))[used],
            keypoint_vertices={
                keypoint: [int(np.searchsorted(used, index))]
                for index, keypoint in enumerate([*self.outline, *self.inside])
            },
        )

    def write_foldnet_directory(self, *, directory: Path) -> Path:
        """
        :param directory: An empty directory.
        :return: The directory, now holding the garment as a FoldNet garment directory.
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
                            names[0]: garment.keypoint_vertices[keypoint]
                            for keypoint, names in self.category.foldnet_names.items()
                            if keypoint in garment.keypoint_vertices
                        }
                    },
                    FoldNetInformationKey.META: {
                        FoldNetInformationKey.NAME: self.category.value
                    },
                }
            )
        )
        return directory

    def position(self, *, keypoint: GarmentKeypoint) -> npt.NDArray[np.float64]:
        """
        :param keypoint: One of the garment's keypoints.
        :return: The keypoint's (x, y, z) position on the table, before any fold.
        """
        return np.array([*({**self.outline, **self.inside}[keypoint]), 0.0])


# %% garments of each category


@dataclass(kw_only=True)
class FlatTShirtGarment(FlatGarment):
    """
    A T-shirt, its outline running through its keypoints in the order of
    :class:`GarmentKeypoint`.
    """

    category: GarmentCategory = GarmentCategory.TSHIRT
    """
    The kind of garment.
    """

    outline: dict[GarmentKeypoint, tuple[float, float]] = field(
        default_factory=lambda: {
            GarmentKeypoint.SHOULDER_LEFT: (-0.18, 0.30),
            GarmentKeypoint.NECK_LEFT: (-0.07, 0.33),
            GarmentKeypoint.NECK_RIGHT: (0.07, 0.33),
            GarmentKeypoint.SHOULDER_RIGHT: (0.18, 0.30),
            GarmentKeypoint.SLEEVE_RIGHT_TOP: (0.33, 0.20),
            GarmentKeypoint.SLEEVE_RIGHT_BOTTOM: (0.27, 0.10),
            GarmentKeypoint.ARMPIT_RIGHT: (0.20, 0.14),
            GarmentKeypoint.WAIST_RIGHT: (0.20, -0.30),
            GarmentKeypoint.WAIST_LEFT: (-0.20, -0.30),
            GarmentKeypoint.ARMPIT_LEFT: (-0.20, 0.14),
            GarmentKeypoint.SLEEVE_LEFT_BOTTOM: (-0.27, 0.10),
            GarmentKeypoint.SLEEVE_LEFT_TOP: (-0.33, 0.20),
        }
    )
    """
    The (x, y) position of each keypoint on the outline, in order round it, in metres.
    """

    inside: dict[GarmentKeypoint, tuple[float, float]] = field(
        default_factory=lambda: {GarmentKeypoint.NECK_MIDDLE: (0.0, 0.32)}
    )
    """
    The (x, y) position of each keypoint inside the outline, in metres.
    """


@dataclass(kw_only=True)
class FlatHoodieGarment(FlatGarment):
    """
    A hooded top with short sleeves, its hood rising between its neck points.
    """

    category: GarmentCategory = GarmentCategory.HOODIE
    """
    The kind of garment.
    """

    outline: dict[GarmentKeypoint, tuple[float, float]] = field(
        default_factory=lambda: {
            GarmentKeypoint.SHOULDER_LEFT: (-0.20, 0.30),
            GarmentKeypoint.NECK_LEFT: (-0.07, 0.33),
            GarmentKeypoint.HOOD_TOP: (0.0, 0.55),
            GarmentKeypoint.NECK_RIGHT: (0.07, 0.33),
            GarmentKeypoint.SHOULDER_RIGHT: (0.20, 0.30),
            GarmentKeypoint.SLEEVE_RIGHT_TOP: (0.35, 0.20),
            GarmentKeypoint.SLEEVE_RIGHT_BOTTOM: (0.29, 0.10),
            GarmentKeypoint.ARMPIT_RIGHT: (0.21, 0.14),
            GarmentKeypoint.WAIST_RIGHT: (0.21, -0.32),
            GarmentKeypoint.WAIST_LEFT: (-0.21, -0.32),
            GarmentKeypoint.ARMPIT_LEFT: (-0.21, 0.14),
            GarmentKeypoint.SLEEVE_LEFT_BOTTOM: (-0.29, 0.10),
            GarmentKeypoint.SLEEVE_LEFT_TOP: (-0.35, 0.20),
        }
    )
    """
    The (x, y) position of each keypoint on the outline, in order round it, in metres.
    """

    inside: dict[GarmentKeypoint, tuple[float, float]] = field(
        default_factory=lambda: {GarmentKeypoint.NECK_MIDDLE: (0.0, 0.32)}
    )
    """
    The (x, y) position of each keypoint inside the outline, in metres.
    """


@dataclass(kw_only=True)
class FlatTrousersGarment(FlatGarment):
    """
    A pair of trousers, its outline running down the right leg and up the left.
    """

    category: GarmentCategory = GarmentCategory.TROUSERS
    """
    The kind of garment.
    """

    outline: dict[GarmentKeypoint, tuple[float, float]] = field(
        default_factory=lambda: {
            GarmentKeypoint.WAISTBAND_LEFT: (-0.20, 0.45),
            GarmentKeypoint.WAISTBAND_MIDDLE: (0.0, 0.45),
            GarmentKeypoint.WAISTBAND_RIGHT: (0.20, 0.45),
            GarmentKeypoint.HEM_RIGHT_OUTER: (0.24, -0.45),
            GarmentKeypoint.HEM_RIGHT_INNER: (0.06, -0.45),
            GarmentKeypoint.CROTCH: (0.0, 0.25),
            GarmentKeypoint.HEM_LEFT_INNER: (-0.06, -0.45),
            GarmentKeypoint.HEM_LEFT_OUTER: (-0.24, -0.45),
        }
    )
    """
    The (x, y) position of each keypoint on the outline, in order round it, in metres.
    """
