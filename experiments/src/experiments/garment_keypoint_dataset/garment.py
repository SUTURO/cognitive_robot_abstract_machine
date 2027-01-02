"""
Garment meshes whose vertices carry the garment's keypoints, loaded from the FoldNet
dataset.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, replace
from enum import StrEnum
from pathlib import Path

import numpy as np
import numpy.typing as npt
import trimesh
from huggingface_hub import snapshot_download

from krrood.patterns.classproperty import classproperty
from krrood.patterns.path_enumeration import PathEnumeration
from robokudo.types.tshirt_keypoints import GarmentKeypoint

# %% the FoldNet files


class FoldNetGarmentFile(PathEnumeration):
    """
    The files a FoldNet garment directory holds.
    """

    MESH = Path("mesh.obj")
    MATERIAL = Path("material.mtl")
    INFORMATION = Path("mesh_info.json")
    TEXTURE = Path("material_0.png")


class FoldNetInformationKey(StrEnum):
    """
    The keys leading to the keypoints' vertices in a FoldNet garment's information file.
    """

    TRIANGULATION = "triangulation"
    KEYPOINT_INDICES = "keypoint_idx"
    META = "meta"
    NAME = "name"


class FoldNetKeypoint(StrEnum):
    """
    The FoldNet names of the T-shirt keypoints the aRTF Clothes dataset also has; each
    member is named as the :class:`GarmentKeypoint` it is.
    """

    SHOULDER_LEFT = "l_shoulder"
    NECK_LEFT = "l_collar"
    NECK_RIGHT = "r_collar"
    SHOULDER_RIGHT = "r_shoulder"
    SLEEVE_RIGHT_TOP = "r_sleeve_top"
    SLEEVE_RIGHT_BOTTOM = "r_sleeve_bottom"
    ARMPIT_RIGHT = "r_armpit"
    WAIST_RIGHT = "r_corner"
    WAIST_LEFT = "l_corner"
    ARMPIT_LEFT = "l_armpit"
    SLEEVE_LEFT_BOTTOM = "l_sleeve_bottom"
    SLEEVE_LEFT_TOP = "l_sleeve_top"

    @property
    def garment_keypoint(self) -> GarmentKeypoint:
        """
        The aRTF keypoint this FoldNet keypoint is.
        """
        return GarmentKeypoint[self._name_]


class FoldNetCentreKeypoint(StrEnum):
    """
    The FoldNet names of the points on the middle line of a top.
    """

    NECK_FRONT = "neck_f"
    """
    The middle of the front of the neck hem.
    """

    NECK_BACK = "neck_b"
    """
    The middle of the back of the neck hem.
    """

    HOOD_TOP = "hood_top"
    """
    The top of a hood.
    """

    @property
    def garment_keypoint(self) -> GarmentKeypoint:
        """
        The keypoint on the middle line this FoldNet keypoint is: both middles of the
        neck hem are the neck middle.
        """
        if self is FoldNetCentreKeypoint.HOOD_TOP:
            return GarmentKeypoint.HOOD_TOP
        return GarmentKeypoint.NECK_MIDDLE


class FoldNetTrousersKeypoint(StrEnum):
    """
    The FoldNet names of the trousers keypoints; each member is named as the
    :class:`GarmentKeypoint` it is.
    """

    WAISTBAND_LEFT = "l_corner"
    WAISTBAND_MIDDLE = "top_ctr_f"
    WAISTBAND_RIGHT = "r_corner"
    CROTCH = "crotch"
    HEM_LEFT_OUTER = "l_leg_o"
    HEM_LEFT_INNER = "l_leg_i"
    HEM_RIGHT_INNER = "r_leg_i"
    HEM_RIGHT_OUTER = "r_leg_o"

    @property
    def garment_keypoint(self) -> GarmentKeypoint:
        """
        The trousers keypoint this FoldNet keypoint is.
        """
        return GarmentKeypoint[self._name_]


# %% garment categories


class GarmentCategory(StrEnum):
    """
    The kinds of garment FoldNet holds, valued as FoldNet names them, both in its
    directories and in the information file of each garment.
    """

    TSHIRT = "tshirt_sp"
    """
    A short-sleeved T-shirt.
    """

    HOODIE = "hooded_close"
    """
    A hooded top, closed at the front.
    """

    VEST = "vest_close"
    """
    A sleeveless top, closed at the front.
    """

    TROUSERS = "trousers"
    """
    A pair of trousers or shorts.
    """

    @classproperty
    def labelled_keypoints(cls) -> list[GarmentKeypoint]:
        """
        :return: Every keypoint the dataset labels, in the order its annotations list
            them: aRTF's, the centre keypoints, then the trousers'; a garment that lacks
            a keypoint leaves it unlabelled.
        """
        return list(GarmentKeypoint)

    @property
    def has_chest(self) -> bool:
        """
        Whether garments of this category cover the chest, where a print may lie.
        """
        return self is not GarmentCategory.TROUSERS

    @property
    def foldnet_names(self) -> dict[GarmentKeypoint, list[str]]:
        """
        The FoldNet names of each keypoint a garment of this category may carry: one, or
        several when FoldNet marks the keypoint at several points.
        """
        if self is GarmentCategory.TROUSERS:
            foldnet_keypoints = [
                (keypoint.garment_keypoint, keypoint.value)
                for keypoint in FoldNetTrousersKeypoint
            ]
        else:
            foldnet_keypoints = [
                *(
                    (keypoint.garment_keypoint, keypoint.value)
                    for keypoint in FoldNetKeypoint
                ),
                *(
                    (keypoint.garment_keypoint, keypoint.value)
                    for keypoint in FoldNetCentreKeypoint
                ),
            ]
        names: dict[GarmentKeypoint, list[str]] = {}
        for keypoint, name in foldnet_keypoints:
            names.setdefault(keypoint, []).append(name)
        return names


# %% the garment


@dataclass(kw_only=True)
class GarmentMesh:
    """
    A garment's triangle mesh in its own frame, lying on the plane z = 0 with its z-axis
    up, together with the vertices that carry its keypoints.
    """

    vertices: npt.NDArray[np.float64]
    """
    The (x, y, z) position of each vertex in metres, one per row.
    """

    faces: npt.NDArray[np.int64]
    """
    The three vertex indices of each triangle, one per row.
    """

    texture_coordinates: npt.NDArray[np.float64]
    """
    The (u, v) texture coordinate of each vertex, one per row.
    """

    category: GarmentCategory
    """
    The kind of garment.
    """

    keypoint_vertices: dict[GarmentKeypoint, list[int]]
    """
    The indices of the vertices at each keypoint the garment has: one per layer of cloth
    meeting there.
    """

    texture_file: Path | None = None
    """
    The garment's own texture image, ``None`` if it has none.
    """

    @classmethod
    def from_foldnet_directory(cls, *, directory: Path) -> GarmentMesh:
        """
        :param directory: A FoldNet garment directory.
        :return: The garment, moved down so that its lowest vertex lies on z = 0, with
            the keypoints its category may carry that FoldNet labels on it.
        """
        mesh = trimesh.load(
            directory / FoldNetGarmentFile.MESH, process=False, maintain_order=True
        )
        information = json.loads(
            (directory / FoldNetGarmentFile.INFORMATION).read_text()
        )
        keypoint_indices = information[FoldNetInformationKey.TRIANGULATION][
            FoldNetInformationKey.KEYPOINT_INDICES
        ]
        category = GarmentCategory(
            information[FoldNetInformationKey.META][FoldNetInformationKey.NAME]
        )
        vertices = np.asarray(mesh.vertices, dtype=np.float64)
        vertices[:, 2] -= vertices[:, 2].min()
        texture_file = directory / FoldNetGarmentFile.TEXTURE
        return cls(
            vertices=vertices,
            faces=np.asarray(mesh.faces, dtype=np.int64),
            texture_coordinates=np.asarray(mesh.visual.uv, dtype=np.float64),
            category=category,
            keypoint_vertices={
                keypoint: [
                    index
                    for name in names
                    if name in keypoint_indices
                    for index in keypoint_indices[name]
                ]
                for keypoint, names in category.foldnet_names.items()
                if any(name in keypoint_indices for name in names)
            },
            texture_file=texture_file if texture_file.exists() else None,
        )

    def flattened(self, *, thickness: float) -> GarmentMesh:
        """
        :param thickness: The height the garment should have, in metres.
        :return: The garment squashed vertically to that height, still lying on z = 0;
            unchanged if it has no height to squash.
        """
        if self.vertices[:, 2].max() == 0.0:
            return self
        vertices = self.vertices.copy()
        vertices[:, 2] *= thickness / vertices[:, 2].max()
        return replace(self, vertices=vertices)

    def turned_over(self) -> GarmentMesh:
        """
        :return: The garment turned upside down about its x-axis, still lying on z = 0,
            so that the layer that lay on the table lies on top.
        """
        vertices = self.vertices * np.array([1.0, -1.0, -1.0])
        vertices[:, 2] -= vertices[:, 2].min()
        return replace(self, vertices=vertices)

    def keypoint_position(
        self, *, keypoint: GarmentKeypoint
    ) -> npt.NDArray[np.float64]:
        """
        :param keypoint: One of the garment's keypoints.
        :return: The keypoint's position on the uppermost layer of cloth meeting there.
        """
        positions = self.vertices[self.keypoint_vertices[keypoint]]
        return positions[np.argmax(positions[:, 2])]


# %% downloading FoldNet


@dataclass(kw_only=True)
class FoldNetDownload:
    """
    Downloads T-shirts of the FoldNet dataset from Hugging Face.
    """

    repository: str = "Bowie375/FoldNet"
    """
    The Hugging Face dataset repository of FoldNet.
    """

    category_directory: Path = Path("mesh") / "tshirt_sp"
    """
    The directory in the repository holding one directory per T-shirt.
    """

    def download_tshirts(self, *, count: int, directory: Path) -> list[Path]:
        """
        :param count: How many T-shirts to download, the first ones by number.
        :param directory: The directory to download into, keeping the repository's
            layout.
        :return: The directory of each downloaded T-shirt.
        """
        tshirt_directories = [
            self.category_directory / str(index) for index in range(count)
        ]
        snapshot_download(
            repo_id=self.repository,
            repo_type="dataset",
            local_dir=directory,
            allow_patterns=[f"{tshirt}/*" for tshirt in tshirt_directories],
        )
        return [directory / tshirt for tshirt in tshirt_directories]
