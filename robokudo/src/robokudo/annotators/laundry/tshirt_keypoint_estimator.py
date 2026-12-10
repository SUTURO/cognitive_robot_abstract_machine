"""
Estimating the image pixels of the keypoints of a T-shirt in a region of a color image.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
import numpy.typing as npt
import torch
from transformers import VitPoseForPoseEstimation

from robokudo.types.cv import Rect
from semantic_digital_twin.world_description.cloth import Side, TShirtKeypoint

# %% estimated pixels


@dataclass(kw_only=True)
class TShirtKeypointPixels:
    """
    The estimated color image pixel of every keypoint of a T-shirt, with how sure the
    estimator is of each, both in the order of :class:`TShirtKeypoint`.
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
        The same pixels, each given to the keypoint on the other side of the shirt.
        """
        keypoints = list(TShirtKeypoint)
        order = [keypoints.index(keypoint.mirrored) for keypoint in keypoints]
        return TShirtKeypointPixels(
            pixels=self.pixels[order], confidences=self.confidences[order]
        )

    @property
    def left_towards_bottom_left(self) -> TShirtKeypointPixels:
        """
        The same pixels, with the sides named as the aRTF Clothes dataset names them:

        the side called left is the one lying towards the image's bottom-left, so that a
        shirt seen from the back is named like one seen from the front.
        """
        sides = np.array([keypoint.side for keypoint in TShirtKeypoint])
        left_to_right = self.pixels[sides == Side.LEFT].mean(axis=0) - self.pixels[
            sides == Side.RIGHT
        ].mean(axis=0)
        if left_to_right[1] - left_to_right[0] >= 0.0:
            return self
        return self.mirrored

    @classmethod
    def mean(cls, *, estimates: list[TShirtKeypointPixels]) -> TShirtKeypointPixels:
        """
        :param estimates: Estimates of the same keypoints.
        :return: The mean pixel and the mean confidence of each keypoint.
        """
        return cls(
            pixels=np.mean([estimate.pixels for estimate in estimates], axis=0),
            confidences=np.mean(
                [estimate.confidences for estimate in estimates], axis=0
            ),
        )


# %% estimator


@dataclass(kw_only=True)
class TShirtKeypointEstimator:
    """
    Estimates where the keypoints of a T-shirt lie in a color image with a ViTPose model
    trained on T-shirt crops, averaging its estimates of the detected region and of the
    region's mirror image.
    """

    model: VitPoseForPoseEstimation
    """
    The keypoint model, which gives one heatmap per keypoint.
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
        """
        device = "cuda" if torch.cuda.is_available() else "cpu"
        model = VitPoseForPoseEstimation.from_pretrained(directory).to(device).eval()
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
        :param region: The region of the image a T-shirt was detected in.
        :return: The pixel of every keypoint of that T-shirt, with the sides named
            as in :attr:`TShirtKeypointPixels.left_towards_bottom_left`.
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
        all_heatmaps = self.heatmaps(crops=crops)
        estimates = []
        for heatmaps, transform, mirror in zip(
            all_heatmaps, crop_transforms, (False, True)
        ):
            heatmap_pixels, peaks = self.heatmap_peaks(heatmaps=heatmaps)
            crop_pixels = heatmap_pixels * (
                width / heatmaps.shape[2],
                height / heatmaps.shape[1],
            )
            inverse = cv2.invertAffineTransform(transform)
            estimate = TShirtKeypointPixels(
                pixels=crop_pixels @ inverse[:, :2].T + inverse[:, 2],
                confidences=peaks,
            )
            if mirror:
                estimate = estimate.mirrored
            estimates.append(estimate.left_towards_bottom_left)
        return TShirtKeypointPixels.mean(estimates=estimates)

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

    @staticmethod
    def heatmap_peaks(
        *, heatmaps: npt.NDArray[np.float32]
    ) -> tuple[npt.NDArray[np.float64], npt.NDArray[np.float64]]:
        """
        :param heatmaps: One heatmap per keypoint.
        :return: The (x, y) of each heatmap's peak in heatmap cells, refined between
            cells by a parabola through the peak and its neighbours, and the value of
            each peak.
        """
        keypoint_count, rows, columns = heatmaps.shape
        flat = heatmaps.reshape(keypoint_count, -1)
        peak_rows, peak_columns = np.divmod(flat.argmax(axis=1), columns)
        peaks = np.column_stack([peak_columns, peak_rows]).astype(np.float64)
        for keypoint_index, (row, column) in enumerate(zip(peak_rows, peak_columns)):
            heatmap = heatmaps[keypoint_index]
            if 0 < column < columns - 1:
                peaks[keypoint_index, 0] += TShirtKeypointEstimator.parabola_peak(
                    before=heatmap[row, column - 1],
                    at=heatmap[row, column],
                    after=heatmap[row, column + 1],
                )
            if 0 < row < rows - 1:
                peaks[keypoint_index, 1] += TShirtKeypointEstimator.parabola_peak(
                    before=heatmap[row - 1, column],
                    at=heatmap[row, column],
                    after=heatmap[row + 1, column],
                )
        return peaks, flat.max(axis=1).astype(np.float64)

    @staticmethod
    def parabola_peak(*, before: float, at: float, after: float) -> float:
        """
        :param before: The heatmap value one cell before its peak.
        :param at: The value at the peak.
        :param after: The value one cell after the peak.
        :return: How far from the peak cell, between -0.5 and 0.5 cells, the parabola
            through the three values peaks.
        """
        curvature = max(2.0 * at - before - after, 1e-6)
        return float(np.clip(0.5 * (after - before) / curvature, -0.5, 0.5))
