"""
Estimating the image pixels of the keypoints of a garment in a region of a color image.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
import numpy.typing as npt
import torch
from krrood.patterns.classproperty import classproperty
from transformers import VitPoseForPoseEstimation

from robokudo.annotators.laundry.exceptions import KeypointModelMismatch
from robokudo.types.cv import Rect
from robokudo.types.tshirt_keypoints import GarmentKeypoint, GarmentPart, Side

# %% estimated pixels


@dataclass(kw_only=True)
class TShirtKeypointPixels:
    """
    The estimated color image pixel of every keypoint of a garment, with how sure the
    estimator is of each, both in the order of :class:`GarmentKeypoint`.
    """

    pixels: npt.NDArray[np.float64]
    """
    The (x, y) of each keypoint's pixel, one keypoint per row, with sub-pixel precision.
    """

    confidences: npt.NDArray[np.float64]
    """
    How sure the estimator is of each keypoint, between 0 and 1.
    """

    @property
    def mirrored(self) -> TShirtKeypointPixels:
        """
        The same pixels, each given to the keypoint on the other side of the garment.
        """
        keypoints = list(GarmentKeypoint)
        order = [keypoints.index(keypoint.mirrored) for keypoint in keypoints]
        return TShirtKeypointPixels(
            pixels=self.pixels[order], confidences=self.confidences[order]
        )

    def left_towards_bottom_left(
        self, *, minimum_confidence: float
    ) -> TShirtKeypointPixels:
        """
        :param minimum_confidence: How sure the estimator has to be of a keypoint for it
            to count towards naming the sides.
        :return: The same pixels, with the sides named as the aRTF Clothes dataset names
            them: the side called left is the one lying towards the image's bottom-left,
            so that a garment seen from the back is named like one seen from the front.
            The first garment part, in the order of :class:`GarmentPart`, with
            confident keypoints on both sides decides.
        """
        keypoints = list(GarmentKeypoint)
        confident = self.confidences >= minimum_confidence
        for garment_part in GarmentPart:
            left, right = [
                [
                    index
                    for index, keypoint in enumerate(keypoints)
                    if keypoint.garment_part is garment_part
                    and keypoint.side is side
                    and confident[index]
                ]
                for side in Side
            ]
            if not left or not right:
                continue
            left_to_right = self.pixels[left].mean(axis=0) - self.pixels[right].mean(
                axis=0
            )
            if left_to_right[1] - left_to_right[0] >= 0.0:
                return self
            return self.mirrored
        return self

    @classproperty
    def hem_corner_indices(cls) -> list[int]:
        """
        The places of the left and the right hem corner of a top in the order of
        :class:`GarmentKeypoint`.
        """
        keypoints = list(GarmentKeypoint)
        return [
            keypoints.index(GarmentKeypoint.WAIST_LEFT),
            keypoints.index(GarmentKeypoint.WAIST_RIGHT),
        ]

    def hem_corners_coincide(self, *, same_spot_distance: float) -> bool:
        """
        :param same_spot_distance: How far apart, in pixels, two estimates of one spot
            lie at most.
        :return: Whether both hem corners were found on the same spot, though a garment
            has them apart.
        """
        left, right = self.pixels[self.hem_corner_indices]
        return bool(np.linalg.norm(left - right) < same_spot_distance)

    def is_on_same_spot(
        self, *, other: TShirtKeypointPixels, same_spot_distance: float
    ) -> npt.NDArray[np.bool_]:
        """
        :param other: Another estimate of the same keypoints.
        :param same_spot_distance: How far apart, in pixels, two estimates of one spot
            lie at most.
        :return: For each keypoint, whether both estimates found it on the same spot.
        """
        return np.linalg.norm(self.pixels - other.pixels, axis=1) < same_spot_distance

    def combined_with(
        self, *, other: TShirtKeypointPixels, same_spot_distance: float
    ) -> TShirtKeypointPixels:
        """
        :param other: Another estimate of the same keypoints.
        :param same_spot_distance: How far apart, in pixels, two estimates of one spot
            lie at most.
        :return: The mean of each keypoint both estimates found on the same spot, and
            the surer estimate of every other one, the hem corners chosen as a pair.
        """
        same_spot = self.is_on_same_spot(
            other=other, same_spot_distance=same_spot_distance
        )
        combined = self.mean_or_surer(other=other, averaged=same_spot)
        hem_corners = self.hem_corner_indices
        if same_spot[hem_corners].all():
            return combined
        pair = self.surer_hem_corners(
            other=other, same_spot_distance=same_spot_distance
        )
        combined.pixels[hem_corners] = pair.pixels[hem_corners]
        combined.confidences[hem_corners] = pair.confidences[hem_corners]
        return combined

    def mean_or_surer(
        self, *, other: TShirtKeypointPixels, averaged: npt.NDArray[np.bool_]
    ) -> TShirtKeypointPixels:
        """
        :param other: Another estimate of the same keypoints.
        :param averaged: For each keypoint, whether to average the two estimates.
        :return: The mean of the averaged keypoints, and the more confident estimate of
            each of the others.
        """
        surer = self.confidences >= other.confidences
        return TShirtKeypointPixels(
            pixels=np.where(
                averaged[:, np.newaxis],
                (self.pixels + other.pixels) / 2,
                np.where(surer[:, np.newaxis], self.pixels, other.pixels),
            ),
            confidences=np.where(
                averaged,
                (self.confidences + other.confidences) / 2,
                np.maximum(self.confidences, other.confidences),
            ),
        )

    def surer_hem_corners(
        self, *, other: TShirtKeypointPixels, same_spot_distance: float
    ) -> TShirtKeypointPixels:
        """
        :param other: Another estimate of the same keypoints, which places the hem
            corners differently.
        :param same_spot_distance: How far apart, in pixels, two estimates of one spot
            lie at most.
        :return: An estimate to take both hem corners from: the mean of the two if they
            only name the corners the other way round, otherwise the surer one that
            finds two corners.
        """
        hem_corners = self.hem_corner_indices
        surer, less_sure = self, other
        if other.confidences[hem_corners].sum() > self.confidences[hem_corners].sum():
            surer, less_sure = other, self
        renamed = less_sure.mirrored
        only_named_differently = surer.is_on_same_spot(
            other=renamed, same_spot_distance=same_spot_distance
        )
        if only_named_differently[hem_corners].all():
            return surer.mean_or_surer(other=renamed, averaged=only_named_differently)
        if surer.hem_corners_coincide(
            same_spot_distance=same_spot_distance
        ) and not less_sure.hem_corners_coincide(same_spot_distance=same_spot_distance):
            return less_sure
        return surer


# %% the model's answer for one crop


@dataclass(kw_only=True)
class CropHeatmaps:
    """
    The heatmaps the keypoint model gave for one crop of a color image.
    """

    heatmaps: npt.NDArray[np.float32]
    """
    One heatmap per keypoint.
    """

    cells_from_pixels: npt.NDArray[np.float64]
    """
    The 2x3 affine transform from color image pixels to heatmap cells.
    """

    def to_image_pixels(
        self, *, cells: npt.NDArray[np.float64]
    ) -> npt.NDArray[np.float64]:
        """
        :param cells: The (x, y) of points in heatmap cells, one point per row.
        :return: The color image pixels of the same points.
        """
        inverse = cv2.invertAffineTransform(self.cells_from_pixels)
        return cells @ inverse[:, :2].T + inverse[:, 2]

    def outside(
        self, *, pixel: npt.NDArray[np.float64], radius: float, keypoints: list[int]
    ) -> npt.NDArray[np.float32]:
        """
        :param pixel: The (x, y) of a color image pixel.
        :param radius: How far around it the heatmaps are blanked, in pixels.
        :param keypoints: The places of the keypoints whose heatmaps to give.
        :return: Those heatmaps, zero around the pixel.
        """
        _, rows, columns = self.heatmaps.shape
        cell_rows, cell_columns = np.mgrid[0:rows, 0:columns]
        cells = np.stack([cell_columns, cell_rows], axis=-1).reshape(-1, 2)
        distances = np.linalg.norm(
            self.to_image_pixels(cells=cells) - pixel, axis=1
        ).reshape(rows, columns)
        return np.where(distances < radius, 0.0, self.heatmaps[keypoints]).astype(
            np.float32
        )


# %% estimator


@dataclass(kw_only=True)
class TShirtKeypointEstimator:
    """
    Estimates where the keypoints of a garment lie in a color image with a ViTPose model
    trained on garment crops, combining its estimates of the detected region and of the
    region's mirror image.
    """

    model: VitPoseForPoseEstimation
    """
    The keypoint model, which gives one heatmap per :class:`GarmentKeypoint`.
    """

    side_naming_confidence: float = 0.1
    """
    How sure the model has to be of a keypoint for it to count towards naming the sides,
    see :meth:`TShirtKeypointPixels.left_towards_bottom_left`.
    """

    same_spot_share: float = 0.05
    """
    How far apart two estimates of one spot lie at most, as a share of the detected
    region's diagonal.
    """

    second_hem_corner_confidence: float = 0.1
    """
    How strongly the model has to respond to a second hem corner for it to be used where
    it was surest of both on the same one.
    """

    heatmap_smoothing: float = 2.0
    """
    The standard deviation, in heatmap cells, of the Gaussian the heatmaps are smoothed
    with before their peaks are located; that of the Gaussians the model was trained on.
    """

    region_padding: float = 1.25
    """
    How much larger than the detected region, widened to the model's aspect ratio, the
    crop the model sees is; the model was trained with this padding.
    """

    pixel_mean: npt.NDArray[np.float32] = field(
        default_factory=lambda: np.array([0.485, 0.456, 0.406], dtype=np.float32)
    )
    """
    The mean of each RGB channel, between 0 and 1, the model's input is centered by.
    """

    pixel_standard_deviation: npt.NDArray[np.float32] = field(
        default_factory=lambda: np.array([0.229, 0.224, 0.225], dtype=np.float32)
    )
    """
    The standard deviation of each RGB channel the model's input is scaled by.
    """

    @classmethod
    def from_directory(cls, *, directory: Path) -> TShirtKeypointEstimator:
        """
        :param directory: A directory the keypoint model was saved to with
            ``save_pretrained``.
        :return: An estimator running the model on the GPU if there is one.
        :raises KeypointModelMismatch: If the model gives a heatmap for other keypoints
            than those of :class:`GarmentKeypoint`.
        """
        device = "cuda" if torch.cuda.is_available() else "cpu"
        model = VitPoseForPoseEstimation.from_pretrained(directory).to(device).eval()
        if model.config.num_labels != len(GarmentKeypoint):
            raise KeypointModelMismatch(
                directory=directory, keypoint_count=model.config.num_labels
            )
        return cls(model=model)

    @property
    def input_size(self) -> tuple[int, int]:
        """
        The (height, width) of the crop the model sees, in pixels.
        """
        height, width = self.model.config.backbone_config.image_size
        return height, width

    def estimate(
        self, *, image: npt.NDArray[np.uint8], region: Rect
    ) -> TShirtKeypointPixels:
        """
        :param image: A color image in RGB channel order.
        :param region: The region of the image a garment was detected in.
        :return: The pixel of every keypoint of that garment, with the sides named
            as in :meth:`TShirtKeypointPixels.left_towards_bottom_left`.
        """
        height, width = self.input_size
        crop_transforms = [
            self.crop_transform(region=region, mirror=mirror)
            for mirror in (False, True)
        ]
        crops = np.stack(
            [
                (
                    (
                        cv2.warpAffine(image, transform, (width, height)).astype(
                            np.float32
                        )
                        / np.iinfo(np.uint8).max
                        - self.pixel_mean
                    )
                    / self.pixel_standard_deviation
                ).transpose(2, 0, 1)
                for transform in crop_transforms
            ]
        )
        views = [
            CropHeatmaps(
                heatmaps=heatmaps,
                cells_from_pixels=np.diag(
                    [heatmaps.shape[2] / width, heatmaps.shape[1] / height]
                )
                @ transform,
            )
            for heatmaps, transform in zip(self.heatmaps(crops=crops), crop_transforms)
        ]
        plain, mirrored = [self.strongest_responses(view=view) for view in views]
        plain, mirrored = [
            estimate.left_towards_bottom_left(
                minimum_confidence=self.side_naming_confidence
            )
            for estimate in (plain, mirrored.mirrored)
        ]
        same_spot_distance = self.same_spot_share * float(
            np.hypot(region.width, region.height)
        )
        return self.separate_hem_corners(
            estimate=plain.combined_with(
                other=mirrored, same_spot_distance=same_spot_distance
            ),
            views=views,
            same_spot_distance=same_spot_distance,
        )

    def strongest_responses(self, *, view: CropHeatmaps) -> TShirtKeypointPixels:
        """
        :param view: The model's answer for one crop.
        :return: The color image pixel each heatmap peaks at, for the keypoint the
            heatmap was given for.
        """
        cells, values = self.heatmap_peaks(heatmaps=view.heatmaps)
        return TShirtKeypointPixels(
            pixels=view.to_image_pixels(cells=cells), confidences=values
        )

    def separate_hem_corners(
        self,
        *,
        estimate: TShirtKeypointPixels,
        views: list[CropHeatmaps],
        same_spot_distance: float,
    ) -> TShirtKeypointPixels:
        """
        :param estimate: An estimate of the keypoints.
        :param views: The model's answers it was made from.
        :param same_spot_distance: How far apart, in pixels, two estimates of one spot
            lie at most.
        :return: The estimate, with the less sure of two hem corners on the same spot
            moved to the strongest response to a hem corner elsewhere, if the model is
            sure enough of it.
        """
        if not estimate.hem_corners_coincide(same_spot_distance=same_spot_distance):
            return estimate
        hem_corners = estimate.hem_corner_indices
        found_corner = estimate.pixels[hem_corners].mean(axis=0)
        pixels, strengths = [], []
        for view in views:
            cells, values = self.heatmap_peaks(
                heatmaps=view.outside(
                    pixel=found_corner,
                    radius=2 * same_spot_distance,
                    keypoints=hem_corners,
                )
            )
            pixels.extend(view.to_image_pixels(cells=cells))
            strengths.extend(values)
        strongest = int(np.argmax(strengths))
        if strengths[strongest] < self.second_hem_corner_confidence:
            return estimate
        less_sure = hem_corners[int(estimate.confidences[hem_corners].argmin())]
        moved = TShirtKeypointPixels(
            pixels=estimate.pixels.copy(), confidences=estimate.confidences.copy()
        )
        moved.pixels[less_sure] = pixels[strongest]
        moved.confidences[less_sure] = strengths[strongest]
        return moved

    def crop_transform(self, *, region: Rect, mirror: bool) -> npt.NDArray[np.float64]:
        """
        :param region: A region of the color image.
        :param mirror: Whether the crop shows the region's mirror image.
        :return: The 2x3 affine transform from color image pixels to the pixels of the
            crop the model sees of the region, centered on the region and padded.
        """
        height, width = self.input_size
        region_width, region_height = float(region.width), float(region.height)
        center = np.array(
            [region.pos.x + region_width / 2, region.pos.y + region_height / 2]
        )
        if region_width / region_height > width / height:
            region_height = region_width * height / width
        else:
            region_width = region_height * width / height
        scale = width / (region_width * self.region_padding)
        transform = np.array([[scale, 0.0, 0.0], [0.0, scale, 0.0]])
        transform[:, 2] = np.array([width / 2, height / 2]) - scale * center
        if not mirror:
            return transform
        return np.array([[-1.0, 0.0, width - 1.0], [0.0, 1.0, 0.0]]) @ np.vstack(
            [transform, [0.0, 0.0, 1.0]]
        )

    def heatmaps(self, *, crops: npt.NDArray[np.float32]) -> npt.NDArray[np.float32]:
        """
        :param crops: Normalized crops, one (channel, row, column) image per crop.
        :return: One heatmap per keypoint for each crop.
        """
        device = self.model.device
        pixel_values = torch.from_numpy(crops).to(device)
        # a model with several experts needs to be told which one to use
        dataset_index = (
            torch.zeros(len(crops), dtype=torch.long, device=device)
            if self.model.config.backbone_config.num_experts > 1
            else None
        )
        with (
            torch.no_grad(),
            torch.autocast(
                device_type=device.type,
                dtype=torch.bfloat16,
                enabled=device.type == "cuda",
            ),
        ):
            output = self.model(pixel_values=pixel_values, dataset_index=dataset_index)
        return output.heatmaps.float().cpu().numpy()

    def heatmap_peaks(
        self, *, heatmaps: npt.NDArray[np.float32]
    ) -> tuple[npt.NDArray[np.float64], npt.NDArray[np.float64]]:
        """
        :param heatmaps: One heatmap per keypoint.
        :return: The (x, y) of each heatmap's peak in heatmap cells, and the value of
            each peak. The peak is located in the heatmap smoothed by
            :attr:`heatmap_smoothing` and refined between cells by the second-order
            Taylor expansion of its logarithm (DARK, Zhang et al., CVPR 2020).
        """
        keypoint_count, rows, columns = heatmaps.shape
        peaks = np.zeros((keypoint_count, 2))
        values = np.zeros(keypoint_count)
        for keypoint_index, heatmap in enumerate(heatmaps.astype(np.float32)):
            smoothed = cv2.GaussianBlur(heatmap, (0, 0), self.heatmap_smoothing)
            smoothed *= heatmap.max() / max(float(smoothed.max()), 1e-9)
            row, column = np.unravel_index(int(np.argmax(smoothed)), smoothed.shape)
            peaks[keypoint_index] = (column, row)
            values[keypoint_index] = heatmap[row, column]
            if not (0 < column < columns - 1 and 0 < row < rows - 1):
                continue
            peaks[keypoint_index] -= self.taylor_step(
                logarithm=np.log(np.maximum(smoothed, 1e-10).astype(np.float64)),
                row=int(row),
                column=int(column),
            )
        return peaks, values

    @staticmethod
    def taylor_step(
        *, logarithm: npt.NDArray[np.float64], row: int, column: int
    ) -> npt.NDArray[np.float64]:
        """
        :param logarithm: The logarithm of a smoothed heatmap.
        :param row: The row of its peak cell, not on the border.
        :param column: The column of its peak cell, not on the border.
        :return: The (x, y) step, in cells, from the peak cell back to the maximum of
            the second-order Taylor expansion of the logarithm there; no step where the
            expansion has no maximum within one cell.
        """
        gradient = 0.5 * np.array(
            [
                logarithm[row, column + 1] - logarithm[row, column - 1],
                logarithm[row + 1, column] - logarithm[row - 1, column],
            ]
        )
        xx = (
            logarithm[row, column + 1]
            - 2 * logarithm[row, column]
            + logarithm[row, column - 1]
        )
        yy = (
            logarithm[row + 1, column]
            - 2 * logarithm[row, column]
            + logarithm[row - 1, column]
        )
        xy = 0.25 * (
            logarithm[row + 1, column + 1]
            - logarithm[row + 1, column - 1]
            - logarithm[row - 1, column + 1]
            + logarithm[row - 1, column - 1]
        )
        hessian = np.array([[xx, xy], [xy, yy]])
        if np.linalg.det(hessian) <= 1e-12 or xx >= 0:
            return np.zeros(2)
        step = np.linalg.solve(hessian, gradient)
        if np.abs(step).max() >= 1.0:
            return np.zeros(2)
        return step
