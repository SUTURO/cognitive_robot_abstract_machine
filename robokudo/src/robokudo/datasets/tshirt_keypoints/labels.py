"""
The keypoint labels of a rendered scene: where each keypoint lies in the image, and
whether the camera sees it.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum

import numpy as np
import numpy.typing as npt

from robokudo.datasets.tshirt_keypoints.rendering import RenderedFrame
from robokudo.datasets.tshirt_keypoints.scene import TShirtScene
from semantic_digital_twin.world_description.cloth import TShirtKeypoint

# %% labels


class KeypointVisibility(IntEnum):
    """
    Whether the camera sees a keypoint, valued as the visibility flags of the COCO
    keypoint format.
    """

    OUTSIDE_IMAGE = 0
    """
    The keypoint projects outside the image or lies behind the camera.
    """

    HIDDEN = 1
    """
    The keypoint lies in the image but behind something closer to the camera, such as
    cloth folded over it.
    """

    VISIBLE = 2
    """
    The camera sees the keypoint.
    """


@dataclass(kw_only=True)
class KeypointLabel:
    """
    Where a keypoint lies in an image, in pixels with the centre of the top-left pixel at
    (0, 0), and whether it is seen.
    """

    keypoint: TShirtKeypoint
    """
    The keypoint.
    """

    x: float
    """
    The keypoint's column in the image.
    """

    y: float
    """
    The keypoint's row in the image.
    """

    visibility: KeypointVisibility
    """
    Whether the camera sees the keypoint.
    """


@dataclass(kw_only=True)
class PixelBox:
    """
    An axis-aligned box in an image, in pixels.
    """

    left: float
    """
    The column of the box's left edge.
    """

    top: float
    """
    The row of the box's top edge.
    """

    width: float
    """
    The box's width.
    """

    height: float
    """
    The box's height.
    """

    @classmethod
    def from_mask(cls, *, mask: npt.NDArray[np.bool_]) -> PixelBox | None:
        """
        :param mask: An image mask.
        :return: The smallest box enclosing the mask's pixels, ``None`` if it has none.
        """
        rows, columns = np.nonzero(mask)
        if len(rows) == 0:
            return None
        return cls(
            left=float(columns.min()),
            top=float(rows.min()),
            width=float(columns.max() - columns.min() + 1),
            height=float(rows.max() - rows.min() + 1),
        )


# %% labelling


@dataclass(kw_only=True)
class KeypointLabeller:
    """
    Labels the keypoints of a scene's garment in the frame rendered of it.
    """

    height_tolerance: float = 0.005
    """
    How much higher than a keypoint, in metres, the surface the camera sees at its pixel
    has to lie for the keypoint to count as hidden: more than the cloth is thick at an
    edge, less than a folded layer lies above the cloth beneath it.
    """

    def labels(
        self, *, scene: TShirtScene, frame: RenderedFrame
    ) -> list[KeypointLabel]:
        """
        :param scene: A scene.
        :param frame: The frame rendered of the scene.
        :return: The label of every keypoint, in the order of :class:`TShirtKeypoint`.
        """
        camera_T_world = np.linalg.inv(scene.world_T_camera)
        return [
            self.label(
                keypoint=keypoint,
                camera_points=(
                    scene.garment.vertices[scene.garment.keypoint_vertices[keypoint]]
                    @ camera_T_world[:3, :3].T
                    + camera_T_world[:3, 3]
                ),
                scene=scene,
                frame=frame,
            )
            for keypoint in TShirtKeypoint
        ]

    def label(
        self,
        *,
        keypoint: TShirtKeypoint,
        camera_points: npt.NDArray[np.float64],
        scene: TShirtScene,
        frame: RenderedFrame,
    ) -> KeypointLabel:
        """
        :param keypoint: A keypoint of the scene's garment.
        :param camera_points: The positions of the keypoint's vertices in the camera's
            optical frame, one per row.
        :param scene: The scene.
        :param frame: The frame rendered of the scene.
        :return: The keypoint's label, taken at its vertex nearest to the camera.
        """
        point = camera_points[np.argmin(camera_points[:, 2])]
        world_point = scene.world_T_camera[:3, :3] @ point + scene.world_T_camera[:3, 3]
        intrinsics = scene.camera_model.intrinsic_matrix
        if point[2] <= 0.0:
            return KeypointLabel(
                keypoint=keypoint,
                x=0.0,
                y=0.0,
                visibility=KeypointVisibility.OUTSIDE_IMAGE,
            )
        x, y = (intrinsics @ point)[:2] / point[2]
        column, row = int(round(x)), int(round(y))
        height, width = frame.depth.shape
        if not (0 <= column < width and 0 <= row < height):
            return KeypointLabel(
                keypoint=keypoint, x=x, y=y, visibility=KeypointVisibility.OUTSIDE_IMAGE
            )
        seen_point = (
            np.linalg.inv(intrinsics) @ np.array([column, row, 1.0])
        ) * frame.depth[row, column]
        seen_height = (scene.world_T_camera[:3, :3] @ seen_point)[2] + (
            scene.world_T_camera[2, 3]
        )
        hidden = seen_height > world_point[2] + self.height_tolerance
        return KeypointLabel(
            keypoint=keypoint,
            x=x,
            y=y,
            visibility=(
                KeypointVisibility.HIDDEN if hidden else KeypointVisibility.VISIBLE
            ),
        )
