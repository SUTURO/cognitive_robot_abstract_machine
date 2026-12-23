"""
A scene of the synthetic dataset: a T-shirt lying on a table among other things, the
lights above it and the robot's head camera looking at it.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from enum import StrEnum

import numpy as np
import numpy.typing as npt
from krrood_spatial_math.spatial_types_2_dimensional import Point2Dimensional

from experiments.garment_keypoint_dataset.appearance import Light
from experiments.garment_keypoint_dataset.garment import GarmentMesh
from semantic_digital_twin.datastructures.camera_model import PinholeCameraModel
from semantic_digital_twin.datastructures.camera_resolution import CameraResolution

# %% the table and the things around the shirt


@dataclass(kw_only=True)
class Table:
    """
    A table standing on the floor, its top at z = 0 of the world frame and its sides
    along the world's x- and y-axes.
    """

    middle: npt.NDArray[np.float64] = field(default_factory=lambda: np.zeros(2))
    """
    The (x, y) middle of the table's top, in metres.
    """

    half_extents: npt.NDArray[np.float64] = field(
        default_factory=lambda: np.array([1.5, 1.5])
    )
    """
    Half the table's (x, y) size, in metres.
    """

    height: float = 0.75
    """
    How high the table's top lies above the floor, in metres.
    """

    def contains(
        self, *, points: npt.NDArray[np.float64], margin: float = 0.0
    ) -> npt.NDArray[np.bool_]:
        """
        :param points: (x, y) points, one per row.
        :param margin: How far inside the table's edges a point must lie, in metres.
        :return: Which of the points lie on the table's top.
        """
        return (np.abs(points - self.middle) <= self.half_extents - margin).all(axis=1)


class DistractorShape(StrEnum):
    """
    The shapes of the things lying around the T-shirt.
    """

    BOX = "box"
    CYLINDER = "cylinder"
    SPHERE = "sphere"
    CABLE = "cable"
    """
    A thin capsule lying on its side.
    """


@dataclass(kw_only=True)
class Distractor:
    """
    A thing that is not a T-shirt, standing or lying in the scene.
    """

    shape: DistractorShape
    """
    The thing's shape.
    """

    position: npt.NDArray[np.float64]
    """
    The (x, y, z) position of the thing's middle in the world frame, in metres.
    """

    world_R_distractor: npt.NDArray[np.float64]
    """
    The 3x3 orientation of the thing in the world frame; a cable lies along its z-axis.
    """

    size: npt.NDArray[np.float64]
    """
    The thing's three half sizes in metres, as MuJoCo sizes a geom of its shape.
    """

    color: npt.NDArray[np.float64]
    """
    The thing's (red, green, blue) color, each between 0 and 1.
    """


@dataclass(kw_only=True)
class DistractorBody:
    """
    The size and orientation of a thing around the T-shirt, before it is placed.
    """

    size: npt.NDArray[np.float64]
    """
    The thing's three half sizes in metres, as MuJoCo sizes a geom of its shape.
    """

    world_R_distractor: npt.NDArray[np.float64]
    """
    The 3x3 orientation of the thing in the world frame.
    """

    reach: float
    """
    How far the thing reaches from its middle across the table, in metres.
    """

    half_height: float
    """
    Half the thing's height, in metres.
    """


# %% the scene


@dataclass(kw_only=True)
class TShirtScene:
    """
    A T-shirt lying on a table at z = 0 of the world frame, seen by a camera.
    """

    garment: GarmentMesh
    """
    The T-shirt, with its vertices in the world frame.
    """

    garment_texture: npt.NDArray[np.uint8]
    """
    The RGB texture of the T-shirt.
    """

    table_texture: npt.NDArray[np.uint8]
    """
    The RGB texture of the table.
    """

    lights: list[Light]
    """
    The lights above the table.
    """

    camera_model: PinholeCameraModel
    """
    The projection of the camera.
    """

    world_T_camera: npt.NDArray[np.float64]
    """
    The 4x4 pose of the camera's optical frame in the world frame: x to the right of the
    image, y down it and z along the viewing direction.
    """

    table: Table = field(default_factory=Table)
    """
    The table the T-shirt lies on.
    """

    floor_texture: npt.NDArray[np.uint8] = field(
        default_factory=lambda: np.full((8, 8, 3), 128, dtype=np.uint8)
    )
    """
    The RGB texture of the floor the table stands on.
    """

    distractors: list[Distractor] = field(default_factory=list)
    """
    The things lying on the table beside the T-shirt and standing on the floor.
    """


# %% the robot's camera


@dataclass(kw_only=True)
class HSRHeadCamera:
    """
    The color camera in the HSR's head that the dataset's images are rendered from.
    """

    camera_model: PinholeCameraModel = field(
        default_factory=lambda: PinholeCameraModel(
            image_resolution=CameraResolution(width=640, height=480),
            focal_length_x=537.9904068824313,
            focal_length_y=539.0912280416167,
            principal_point=Point2Dimensional(x=321.2409937918118, y=237.1101447873549),
        )
    )
    """
    The projection of the camera, as ``/head_rgbd_sensor/rgb/camera_info`` reported it
    in the doing-laundry recordings.
    """


# %% placing the shirt and the camera


@dataclass(kw_only=True)
class GarmentPlacement:
    """
    Lays a garment on the table at a random turn and offset from the world's origin.
    """

    maximum_offset: float = 0.1
    """
    How far, in metres, the garment's middle may lie from the world's origin along x
    and along y.
    """

    def place(
        self, *, garment: GarmentMesh, random: np.random.Generator
    ) -> GarmentMesh:
        """
        :param garment: A garment in its own frame, centred on its own origin.
        :param random: The source of randomness.
        :return: The garment turned about the vertical axis by a random angle and moved
            by a random offset, in the world frame.
        """
        angle = random.uniform(0.0, 2.0 * math.pi)
        rotation = np.array(
            [[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]]
        )
        vertices = garment.vertices.copy()
        middle = (vertices[:, :2].min(axis=0) + vertices[:, :2].max(axis=0)) / 2.0
        vertices[:, :2] = (vertices[:, :2] - middle) @ rotation.T + random.uniform(
            -self.maximum_offset, self.maximum_offset, 2
        )
        return replace(garment, vertices=vertices)


@dataclass(kw_only=True)
class CameraPlacement:
    """
    Places the camera above the table looking down at the garment from a random
    direction, as the robot's head would.
    """

    distance_range: tuple[float, float] = (0.5, 1.5)
    """
    The nearest and farthest the camera is from the point it looks at, in metres.
    """

    elevation_range: tuple[float, float] = (math.radians(35.0), math.radians(85.0))
    """
    The lowest and highest angle above the table the camera looks down from, in radians.
    """

    target_offset: float = 0.1
    """
    How far, in metres, the point the camera looks at may lie from the garment's middle
    along x and along y.
    """

    def world_T_camera(
        self, *, garment: GarmentMesh, random: np.random.Generator
    ) -> npt.NDArray[np.float64]:
        """
        :param garment: The garment in the world frame.
        :param random: The source of randomness.
        :return: The 4x4 pose of the camera's optical frame in the world frame.
        """
        middle = (garment.vertices.min(axis=0) + garment.vertices.max(axis=0)) / 2.0
        target = np.array(
            [
                *(
                    middle[:2]
                    + random.uniform(-self.target_offset, self.target_offset, 2)
                ),
                0.0,
            ]
        )
        distance = random.uniform(*self.distance_range)
        elevation = random.uniform(*self.elevation_range)
        azimuth = random.uniform(0.0, 2.0 * math.pi)
        position = target + distance * np.array(
            [
                math.cos(elevation) * math.cos(azimuth),
                math.cos(elevation) * math.sin(azimuth),
                math.sin(elevation),
            ]
        )
        forward = (target - position) / np.linalg.norm(target - position)
        right = np.cross(forward, np.array([0.0, 0.0, 1.0]))
        right /= np.linalg.norm(right)
        down = np.cross(forward, right)
        world_T_camera = np.eye(4)
        world_T_camera[:3, :3] = np.column_stack([right, down, forward])
        world_T_camera[:3, 3] = position
        return world_T_camera


# %% placing the table and the things around the shirt


@dataclass(kw_only=True)
class SurroundingsSampler:
    """
    Places a table under a garment and random things beside it on the table and on the
    floor, clear of the garment.
    """

    table_size_range: tuple[float, float] = (0.6, 2.4)
    """
    The shortest and longest side of the table, in metres, unless the garment needs a
    longer one.
    """

    table_height_range: tuple[float, float] = (0.4, 0.9)
    """
    The lowest and highest the table's top lies above the floor, in metres.
    """

    garment_margin: float = 0.03
    """
    How far, in metres, the garment lies at least from the table's edges, and the things
    on the table from the garment.
    """

    maximum_distractors: int = 6
    """
    The most things placed around the garment.
    """

    object_size_range: tuple[float, float] = (0.02, 0.12)
    """
    The smallest and largest half size of a box, cylinder or sphere, in metres.
    """

    cable_radius_range: tuple[float, float] = (0.003, 0.008)
    """
    The thinnest and thickest radius of a cable, in metres.
    """

    cable_half_length_range: tuple[float, float] = (0.1, 0.5)
    """
    The shortest and longest half length of a cable, in metres.
    """

    floor_share: float = 0.3
    """
    The share of the things that stand on the floor instead of the table.
    """

    floor_radius: float = 1.5
    """
    How far, in metres, a thing on the floor may lie from the table's edge.
    """

    attempts_per_distractor: int = 20
    """
    How many places are tried for a thing on the table before it is left out.
    """

    def table(self, *, garment: GarmentMesh, random: np.random.Generator) -> Table:
        """
        :param garment: The garment in the world frame.
        :param random: The source of randomness.
        :return: A table of random size and height that the garment lies on, at least
            :attr:`garment_margin` from its edges, at a random place under the garment.
        """
        low, high = (
            garment.vertices[:, :2].min(axis=0),
            garment.vertices[:, :2].max(axis=0),
        )
        half_extents = np.maximum(
            random.uniform(*self.table_size_range, 2) / 2.0,
            (high - low) / 2.0 + self.garment_margin,
        )
        slack = half_extents - (high - low) / 2.0 - self.garment_margin
        return Table(
            middle=(low + high) / 2.0 + random.uniform(-1.0, 1.0, 2) * slack,
            half_extents=half_extents,
            height=random.uniform(*self.table_height_range),
        )

    def distractors(
        self, *, garment: GarmentMesh, table: Table, random: np.random.Generator
    ) -> list[Distractor]:
        """
        :param garment: The garment in the world frame.
        :param table: The table the garment lies on.
        :param random: The source of randomness.
        :return: Random things on the table, each at least :attr:`garment_margin` clear
            of the box around the garment, and on the floor around the table.
        """
        distractors = []
        for _ in range(int(random.integers(0, self.maximum_distractors + 1))):
            shape = DistractorShape(random.choice(list(DistractorShape)))
            on_floor = (
                shape is not DistractorShape.CABLE
                and random.random() < self.floor_share
            )
            body = self.random_body(shape=shape, random=random)
            if on_floor:
                position = self.floor_position(table=table, random=random)
            else:
                position = self.table_position(
                    garment=garment, table=table, reach=body.reach, random=random
                )
                if position is None:
                    continue
            distractors.append(
                Distractor(
                    shape=shape,
                    position=np.array(
                        [
                            *position,
                            body.half_height - (table.height if on_floor else 0.0),
                        ]
                    ),
                    world_R_distractor=body.world_R_distractor,
                    size=body.size,
                    color=random.uniform(0.0, 1.0, 3),
                )
            )
        return distractors

    def random_body(
        self, *, shape: DistractorShape, random: np.random.Generator
    ) -> DistractorBody:
        """
        :param shape: The thing's shape.
        :param random: The source of randomness.
        :return: A body of the shape, of random size, standing upright or, for a cable,
            lying on its side, turned about the vertical axis by a random angle.
        """
        yaw = random.uniform(0.0, 2.0 * math.pi)
        turn = np.array(
            [
                [math.cos(yaw), -math.sin(yaw), 0.0],
                [math.sin(yaw), math.cos(yaw), 0.0],
                [0.0, 0.0, 1.0],
            ]
        )
        if shape is DistractorShape.CABLE:
            radius = random.uniform(*self.cable_radius_range)
            half_length = random.uniform(*self.cable_half_length_range)
            lying = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])
            return DistractorBody(
                size=np.array([radius, half_length, 0.0]),
                world_R_distractor=turn @ lying,
                reach=half_length + radius,
                half_height=radius,
            )
        size = random.uniform(*self.object_size_range, 3)
        if shape is DistractorShape.BOX:
            return DistractorBody(
                size=size,
                world_R_distractor=turn,
                reach=float(np.linalg.norm(size[:2])),
                half_height=size[2],
            )
        if shape is DistractorShape.CYLINDER:
            return DistractorBody(
                size=np.array([size[0], size[2], 0.0]),
                world_R_distractor=turn,
                reach=size[0],
                half_height=size[2],
            )
        return DistractorBody(
            size=np.array([size[0], 0.0, 0.0]),
            world_R_distractor=turn,
            reach=size[0],
            half_height=size[0],
        )

    def table_position(
        self,
        *,
        garment: GarmentMesh,
        table: Table,
        reach: float,
        random: np.random.Generator,
    ) -> npt.NDArray[np.float64] | None:
        """
        :param garment: The garment in the world frame.
        :param table: The table.
        :param reach: How far the thing reaches from its middle across the table.
        :param random: The source of randomness.
        :return: A random (x, y) place on the table clear of the garment, ``None`` if
            none was found within :attr:`attempts_per_distractor` tries.
        """
        low = garment.vertices[:, :2].min(axis=0) - reach - self.garment_margin
        high = garment.vertices[:, :2].max(axis=0) + reach + self.garment_margin
        for _ in range(self.attempts_per_distractor):
            position = table.middle + random.uniform(-1.0, 1.0, 2) * table.half_extents
            if not ((position > low) & (position < high)).all():
                return position
        return None

    def floor_position(
        self, *, table: Table, random: np.random.Generator
    ) -> npt.NDArray[np.float64]:
        """
        :param table: The table.
        :param random: The source of randomness.
        :return: A random (x, y) place on the floor beside the table, up to
            :attr:`floor_radius` from its edge.
        """
        angle = random.uniform(0.0, 2.0 * math.pi)
        direction = np.array([math.cos(angle), math.sin(angle)])
        to_edge = float(
            np.min(table.half_extents / np.maximum(np.abs(direction), 1e-9))
        )
        return table.middle + direction * (
            to_edge + random.uniform(0.1, self.floor_radius)
        )
