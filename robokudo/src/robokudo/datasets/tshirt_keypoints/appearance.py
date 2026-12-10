"""
Random looks of the T-shirts and tables in the synthetic dataset: their textures, the
prints on the T-shirts' fronts and the lights shining on them.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import StrEnum

import cv2
import numpy as np
import numpy.typing as npt

from robokudo.datasets.tshirt_keypoints.folding import ShirtKeypointPositions
from robokudo.datasets.tshirt_keypoints.garment import GarmentMesh
from semantic_digital_twin.world_description.cloth import TShirtKeypoint

# %% textures


class TextureStyle(StrEnum):
    """
    The kinds of pattern a texture is drawn with.
    """

    SOLID = "solid"
    """
    One color, with slight noise.
    """

    STRIPES = "stripes"
    """
    Parallel stripes of two colors.
    """

    CHECKS = "checks"
    """
    A checkerboard of two colors.
    """

    SPECKLES = "speckles"
    """
    A base color strewn with small specks of others, like terrazzo or melange fabric.
    """

    GARMENT_TEXTURE = "garment_texture"
    """
    The garment's own texture from its dataset; only garments have one.
    """


@dataclass(kw_only=True)
class TextureGenerator:
    """
    Draws random RGB textures.
    """

    size: int = 256
    """
    The width and height of each texture, in pixels.
    """

    noise_level: float = 8.0
    """
    The standard deviation of the noise added to every texture, in color values.
    """

    def texture(
        self, *, style: TextureStyle, random: np.random.Generator
    ) -> npt.NDArray[np.uint8]:
        """
        :param style: The pattern to draw; :attr:`TextureStyle.GARMENT_TEXTURE` is read
            from a file instead and cannot be drawn.
        :param random: The source of randomness.
        :return: A (size, size, 3) RGB texture.
        """
        first, second = random.integers(0, 256, (2, 3))
        texture = np.empty((self.size, self.size, 3), dtype=np.float64)
        texture[:] = first
        if style is TextureStyle.STRIPES:
            period = int(random.integers(8, self.size // 4))
            columns = np.arange(self.size)
            texture[:, (columns // max(period // 2, 1)) % 2 == 1] = second
            angle = random.uniform(0.0, 180.0)
            rotation = cv2.getRotationMatrix2D(
                (self.size / 2, self.size / 2), angle, 1.5
            )
            texture = cv2.warpAffine(
                texture, rotation, (self.size, self.size), borderMode=cv2.BORDER_REFLECT
            )
        elif style is TextureStyle.CHECKS:
            period = int(random.integers(8, self.size // 4))
            rows, columns = np.indices((self.size, self.size)) // max(period // 2, 1)
            texture[(rows + columns) % 2 == 1] = second
        elif style is TextureStyle.SPECKLES:
            specks = random.random((self.size, self.size)) < random.uniform(0.05, 0.3)
            texture[specks] = random.integers(0, 256, (int(specks.sum()), 3))
        texture += random.normal(0.0, self.noise_level, texture.shape)
        return np.clip(texture, 0, 255).astype(np.uint8)


# %% prints on the front of a T-shirt


class PrintElement(StrEnum):
    """
    The kinds of shape a print on a T-shirt is drawn from.
    """

    TEXT = "text"
    """
    A line of random letters.
    """

    DISC = "disc"
    """
    A filled circle.
    """

    PANEL = "panel"
    """
    A filled rectangle.
    """

    PICTURE = "picture"
    """
    A rectangle of smooth color noise, like a printed photograph.
    """


@dataclass(kw_only=True)
class GarmentPrint:
    """
    A picture printed on a garment: its colors, and which of its pixels carry ink.
    """

    color: npt.NDArray[np.uint8]
    """
    The (height, width, 3) RGB picture.
    """

    ink: npt.NDArray[np.bool_]
    """
    The (height, width) pixels of the picture that are printed; the cloth shows through
    the others.
    """


@dataclass(kw_only=True)
class PrintGenerator:
    """
    Draws random prints of letters and shapes, as T-shirts carry on their fronts.
    """

    size: int = 256
    """
    The width and height of each print, in pixels.
    """

    maximum_elements: int = 5
    """
    The most shapes a print is drawn from; it has at least two.
    """

    def garment_print(self, *, random: np.random.Generator) -> GarmentPrint:
        """
        :param random: The source of randomness.
        :return: A print of random shapes and letters in random colors.
        """
        color = np.zeros((self.size, self.size, 3), dtype=np.uint8)
        ink = np.zeros((self.size, self.size), dtype=np.uint8)
        for _ in range(int(random.integers(2, self.maximum_elements + 1))):
            element = PrintElement(random.choice(list(PrintElement)))
            shape = np.zeros_like(ink)
            corner = random.integers(self.size // 4, 3 * self.size // 4, 2)
            extent = random.integers(self.size // 4, 3 * self.size // 4, 2)
            if element is PrintElement.TEXT:
                letters = "".join(
                    random.choice(list("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789"), 6)
                )[: int(random.integers(2, 7))]
                font = int(random.choice([0, 1, 2, 3, 4, 6, 7]))
                thickness = int(random.integers(3, 14))
                (width, height), _ = cv2.getTextSize(letters, font, 1.0, thickness)
                scale = random.uniform(0.5, 0.95) * self.size / width
                cv2.putText(
                    shape,
                    letters,
                    (
                        int((self.size - width * scale) / 2),
                        int(corner[1] + height * scale / 2),
                    ),
                    font,
                    scale,
                    1,
                    thickness,
                )
            elif element is PrintElement.DISC:
                cv2.circle(
                    shape,
                    tuple(int(value) for value in corner),
                    int(extent[0]) // 2,
                    1,
                    -1,
                )
            else:
                cv2.rectangle(
                    shape,
                    tuple(int(value) for value in corner - extent // 2),
                    tuple(int(value) for value in corner + extent // 2),
                    1,
                    -1,
                )
            drawn = shape.astype(bool)
            if element is PrintElement.PICTURE:
                noise = random.integers(0, 256, (4, 4, 3)).astype(np.uint8)
                picture = cv2.resize(
                    noise, (self.size, self.size), interpolation=cv2.INTER_CUBIC
                )
                color[drawn] = picture[drawn]
            else:
                color[drawn] = random.integers(0, 256, 3)
            ink |= shape
        return GarmentPrint(color=color, ink=ink.astype(bool))


@dataclass(kw_only=True)
class PrintPlacement:
    """
    Where a print lies on a garment lying flat: a square, upright on the garment.
    """

    middle: npt.NDArray[np.float64]
    """
    The (x, y) middle of the print on the table, in metres.
    """

    upward: npt.NDArray[np.float64]
    """
    The (x, y) unit direction from the print's bottom to its top.
    """

    side: float
    """
    The length of the print's sides, in metres.
    """

    def picture_positions(
        self, *, cloth_points: npt.NDArray[np.float64]
    ) -> npt.NDArray[np.float64]:
        """
        :param cloth_points: (x, y) points on the table, one per row.
        :return: Each point's position on the print, from 0 to 1 rightward and downward
            as the print is seen from above.
        """
        rightward = np.array([self.upward[1], -self.upward[0]])
        offsets = cloth_points - self.middle
        return (
            np.column_stack([offsets @ rightward, offsets @ -self.upward]) / self.side
            + 0.5
        )


@dataclass(kw_only=True)
class ChestPrinting:
    """
    Prints a picture onto the chest of a T-shirt's upper layer, through the texture the
    shirt's cloth is drawn with.
    """

    texture_size: int = 1024
    """
    The width and height, in pixels, of the texture the print is drawn into.
    """

    width_fraction_range: tuple[float, float] = (0.3, 0.8)
    """
    The narrowest and widest the print is, as a fraction of the distance between the
    armpits.
    """

    depth_fraction_range: tuple[float, float] = (0.1, 0.5)
    """
    Where between the armpits and the bottom of the shirt the print's middle lies, as a
    fraction of that distance.
    """

    upper_layer_height: float = 0.75
    """
    The fraction of the shirt's height that a triangle's corners all lie above to belong
    to the upper layer.
    """

    def printed_texture(
        self,
        *,
        texture: npt.NDArray[np.uint8],
        garment: GarmentMesh,
        garment_print: GarmentPrint,
        random: np.random.Generator,
    ) -> npt.NDArray[np.uint8]:
        """
        :param texture: The RGB texture of the shirt's cloth.
        :param garment: The shirt lying flat, unfolded and not turned over.
        :param garment_print: The picture to print.
        :param random: The source of randomness.
        :return: The texture, scaled to :attr:`texture_size`, with the picture printed
            upright on the upper layer's chest at a random size and depth.
        """
        printed = cv2.resize(
            texture,
            (self.texture_size, self.texture_size),
            interpolation=cv2.INTER_LINEAR,
        )
        keypoints = ShirtKeypointPositions(garment=garment)
        armpit_distance = float(
            np.linalg.norm(
                keypoints.position(keypoint=TShirtKeypoint.ARMPIT_LEFT)
                - keypoints.position(keypoint=TShirtKeypoint.ARMPIT_RIGHT)
            )
        )
        placement = PrintPlacement(
            middle=keypoints.armpit_middle
            + random.uniform(*self.depth_fraction_range)
            * (keypoints.waist_middle - keypoints.armpit_middle),
            upward=keypoints.length_direction,
            side=random.uniform(*self.width_fraction_range) * armpit_distance,
        )
        heights = garment.vertices[:, 2]
        upper = heights > self.upper_layer_height * heights.max()
        for face in garment.faces[upper[garment.faces].all(axis=1)]:
            self.print_onto_triangle(
                texture=printed,
                texture_corners=garment.texture_coordinates[face] * self.texture_size,
                cloth_corners=garment.vertices[face, :2],
                placement=placement,
                garment_print=garment_print,
            )
        return printed

    @staticmethod
    def print_onto_triangle(
        *,
        texture: npt.NDArray[np.uint8],
        texture_corners: npt.NDArray[np.float64],
        cloth_corners: npt.NDArray[np.float64],
        placement: PrintPlacement,
        garment_print: GarmentPrint,
    ) -> None:
        """
        Color the texels of one triangle of cloth that the print's ink covers.

        :param texture: The texture to print into, in place; MuJoCo reads its rows in the
            order of the texture coordinate v.
        :param texture_corners: The triangle's three corners in texels, as (u, v) rows.
        :param cloth_corners: The triangle's three corners on the cloth, as (x, y) rows
            in metres.
        :param placement: Where the print lies on the cloth.
        :param garment_print: The picture printed.
        """
        low = np.floor(texture_corners.min(axis=0)).astype(int)
        high = np.ceil(texture_corners.max(axis=0)).astype(int)
        columns, rows = np.meshgrid(
            np.arange(low[0], high[0] + 1), np.arange(low[1], high[1] + 1)
        )
        texels = np.column_stack([columns.ravel(), rows.ravel()]) + 0.5
        edges = np.column_stack(
            [
                texture_corners[1] - texture_corners[0],
                texture_corners[2] - texture_corners[0],
            ]
        )
        if abs(np.linalg.det(edges)) < 1e-9:
            return
        weights = np.linalg.solve(edges, (texels - texture_corners[0]).T).T
        inside = (weights >= 0.0).all(axis=1) & (weights.sum(axis=1) <= 1.0)
        cloth = cloth_corners[0] + weights[inside] @ np.vstack(
            [cloth_corners[1] - cloth_corners[0], cloth_corners[2] - cloth_corners[0]]
        )
        picture = placement.picture_positions(cloth_points=cloth)
        size = garment_print.ink.shape[0]
        on_picture = ((picture >= 0.0) & (picture < 1.0)).all(axis=1)
        pixels = (picture[on_picture] * size).astype(int)
        inked = garment_print.ink[pixels[:, 1], pixels[:, 0]]
        targets = np.floor(texels[inside][on_picture][inked]).astype(int)
        in_texture = ((targets >= 0) & (targets < texture.shape[0])).all(axis=1)
        targets, pixels = targets[in_texture], pixels[inked][in_texture]
        texture[targets[:, 1], targets[:, 0]] = garment_print.color[
            pixels[:, 1], pixels[:, 0]
        ]


# %% lights


@dataclass(kw_only=True)
class Light:
    """
    A point light above the table.
    """

    position: npt.NDArray[np.float64]
    """
    The (x, y, z) position of the light in the world frame, in metres.
    """

    diffuse: npt.NDArray[np.float64]
    """
    The (red, green, blue) diffuse intensity of the light, each between 0 and 1.
    """


@dataclass(kw_only=True)
class LightSampler:
    """
    Places random lights above the table.
    """

    maximum_lights: int = 3
    """
    The most lights a scene has; it has at least one.
    """

    height_range: tuple[float, float] = (1.0, 3.0)
    """
    The lowest and highest a light hangs above the table, in metres.
    """

    horizontal_radius: float = 2.0
    """
    How far, in metres, a light may lie from the scene's middle horizontally.
    """

    intensity_range: tuple[float, float] = (0.3, 0.9)
    """
    The weakest and strongest diffuse intensity of a light.
    """

    def lights(self, *, random: np.random.Generator) -> list[Light]:
        """
        :param random: The source of randomness.
        :return: Between one and :attr:`maximum_lights` lights of slightly tinted white.
        """
        lights = []
        for _ in range(int(random.integers(1, self.maximum_lights + 1))):
            angle = random.uniform(0.0, 2.0 * math.pi)
            radius = random.uniform(0.0, self.horizontal_radius)
            tint = random.uniform(0.85, 1.0, 3)
            lights.append(
                Light(
                    position=np.array(
                        [
                            radius * math.cos(angle),
                            radius * math.sin(angle),
                            random.uniform(*self.height_range),
                        ]
                    ),
                    diffuse=random.uniform(*self.intensity_range) * tint,
                )
            )
        return lights
