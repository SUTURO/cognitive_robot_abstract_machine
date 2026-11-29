"""
The point clouds of object hypotheses, from the depth measurements inside their masks.
"""

from __future__ import annotations

# %% imports
from dataclasses import dataclass, field

import cv2
import numpy
from py_trees.common import Status
from typing_extensions import TYPE_CHECKING

from robokudo.annotators.core import BaseAnnotator
from robokudo.cas import CASViews
from robokudo.types.scene import ObjectHypothesis
from robokudo.utils.cv_helper import get_scaled_color_image_for_depth_image
from robokudo.utils.o3d_helper import get_cloud_from_rgb_depth_and_mask

if TYPE_CHECKING:
    import numpy.typing as numpy_typing


# %% annotator


@dataclass(eq=False, kw_only=True)
class MaskPointCloudAnnotator(BaseAnnotator):
    """
    Gives every object hypothesis that has a mask but no points the points of the depth
    image inside its mask, so that its position can be estimated.
    """

    name: str = __qualname__
    """
    Name of the behaviour-tree node.
    """

    descriptor: BaseAnnotator.Descriptor = field(
        default_factory=BaseAnnotator.Descriptor
    )
    """
    The configuration of the annotator, which has no settings of its own.
    """

    def __post_init__(self) -> None:
        """
        Initialize the behaviour with :attr:`name` and :attr:`descriptor`.
        """
        super().__init__(self.name, self.descriptor)

    def update(self) -> Status:
        """
        Build the point clouds of the masked hypotheses in the CAS.

        :return:``Status.SUCCESS`` once every masked hypothesis without points has them.
        """
        cas = self.get_cas()
        color_to_depth_ratio = cas.color_to_depth_ratio
        depth_image = cas.get(CASViews.DEPTH_IMAGE)
        rgb_image = cv2.cvtColor(
            get_scaled_color_image_for_depth_image(cas, cas.get(CASViews.COLOR_IMAGE)),
            cv2.COLOR_BGR2RGB,
        )
        camera_model = cas.require_camera_observation().effective_camera_model.scaled(
            scale_x=color_to_depth_ratio.horizontal,
            scale_y=color_to_depth_ratio.vertical,
        )
        for hypothesis in cas.filter_annotations_by_type(ObjectHypothesis):
            if hypothesis.points is not None or hypothesis.roi.mask is None:
                continue
            hypothesis.points = get_cloud_from_rgb_depth_and_mask(
                rgb_image=rgb_image,
                depth_image=depth_image,
                mask=self.depth_mask(
                    hypothesis=hypothesis, depth_shape=depth_image.shape[:2]
                ),
                camera_model=camera_model,
                mask_true_value=numpy.iinfo(numpy.uint8).max,
            )
        return Status.SUCCESS

    def depth_mask(
        self, *, hypothesis: ObjectHypothesis, depth_shape: tuple[int, int]
    ) -> numpy_typing.NDArray[numpy.uint8]:
        """
        :param hypothesis: A hypothesis whose mask covers its region of the color image.
        :param depth_shape: The height and width of the depth image.
        :return: The mask of the hypothesis on the whole depth image.
        """
        color_height, color_width = self.get_cas().get(CASViews.COLOR_IMAGE).shape[:2]
        region = hypothesis.roi.roi
        color_mask = numpy.zeros((color_height, color_width), dtype=numpy.uint8)
        color_mask[
            region.pos.y : region.pos.y + region.height,
            region.pos.x : region.pos.x + region.width,
        ] = hypothesis.roi.mask
        depth_height, depth_width = depth_shape
        return cv2.resize(
            color_mask, (depth_width, depth_height), interpolation=cv2.INTER_NEAREST
        )
