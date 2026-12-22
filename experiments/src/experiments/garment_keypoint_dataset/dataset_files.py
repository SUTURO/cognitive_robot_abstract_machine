"""
The files the synthetic dataset is written as: COCO keypoint annotations, YOLO pose
labels with the Ultralytics dataset configuration, and a record of how each image was
made.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum

from experiments.garment_keypoint_dataset.labels import (
    KeypointLabel,
    KeypointVisibility,
    PixelBox,
)
from experiments.garment_keypoint_dataset.garment import (
    GarmentCategory,
)
from robokudo.types.tshirt_keypoints import GarmentKeypoint, GarmentPart

# %% COCO keypoint annotations


class DatasetCategory(IntEnum):
    """
    The object categories of the dataset, valued as their COCO category identifiers,
    which start at 1.
    """

    TSHIRT = 1
    HOODIE = 2
    VEST = 3
    TROUSERS = 4

    @classmethod
    def from_garment_category(cls, *, category: GarmentCategory) -> DatasetCategory:
        """
        :param category: A kind of garment.
        :return: The dataset category of garments of that kind.
        """
        return cls[category.name]

    @property
    def outline_keypoints(self) -> list[GarmentKeypoint]:
        """
        The keypoints along the outline of a garment of this category, in order round it.
        """
        if self is DatasetCategory.TROUSERS:
            return [
                GarmentKeypoint.WAISTBAND_LEFT,
                GarmentKeypoint.WAISTBAND_MIDDLE,
                GarmentKeypoint.WAISTBAND_RIGHT,
                GarmentKeypoint.HEM_RIGHT_OUTER,
                GarmentKeypoint.HEM_RIGHT_INNER,
                GarmentKeypoint.CROTCH,
                GarmentKeypoint.HEM_LEFT_INNER,
                GarmentKeypoint.HEM_LEFT_OUTER,
            ]
        # aRTF's keypoints of a top are the ones on its sides, already in outline order
        return [
            keypoint
            for keypoint in GarmentKeypoint
            if keypoint.garment_part is GarmentPart.TOP and keypoint.side is not None
        ]


@dataclass(kw_only=True)
class CocoCategory:
    """
    A category of the COCO keypoint format, named as the format names its fields.
    """

    id: int
    """
    The category's identifier.
    """

    name: str
    """
    The category's name.
    """

    supercategory: str
    """
    The broader category it belongs to.
    """

    keypoints: list[str]
    """
    The names of the category's keypoints, in the order their annotations list them.
    """

    skeleton: list[list[int]]
    """
    The pairs of keypoints connected for drawing, as 1-based indices.
    """

    @classmethod
    def from_dataset_category(cls, *, category: DatasetCategory) -> CocoCategory:
        """
        :param category: A category of the dataset.
        :return: The category with every keypoint the dataset labels, its outline drawn
            around its own keypoints.
        """
        keypoints = GarmentCategory.labelled_keypoints
        outline = [
            keypoints.index(keypoint) + 1 for keypoint in category.outline_keypoints
        ]
        return cls(
            id=category,
            name=category.name.lower(),
            supercategory="clothing",
            keypoints=list(keypoints),
            skeleton=[list(pair) for pair in zip(outline, outline[1:] + outline[:1])],
        )


@dataclass(kw_only=True)
class CocoImage:
    """
    An image of the COCO format, named as the format names its fields.
    """

    id: int
    """
    The image's identifier.
    """

    file_name: str
    """
    The image's file, relative to the split's image directory.
    """

    width: int
    """
    The image's width in pixels.
    """

    height: int
    """
    The image's height in pixels.
    """


@dataclass(kw_only=True)
class CocoAnnotation:
    """
    A keypoint annotation of the COCO format, named as the format names its fields.
    """

    id: int
    """
    The annotation's identifier.
    """

    image_id: int
    """
    The identifier of the image annotated.
    """

    category_id: int
    """
    The identifier of the annotated object's category.
    """

    bbox: list[float]
    """
    The box around the object as left, top, width and height in pixels.
    """

    area: float
    """
    The box's area in pixels.
    """

    keypoints: list[float]
    """
    The x, y and visibility flag of each keypoint, one after the other.
    """

    num_keypoints: int
    """
    How many keypoints are visible.
    """

    iscrowd: int = 0
    """
    Whether the annotation covers a crowd of objects, never the case here.
    """

    @classmethod
    def from_labels(
        cls,
        *,
        annotation_id: int,
        image_id: int,
        category: DatasetCategory,
        box: PixelBox,
        labels: list[KeypointLabel],
    ) -> CocoAnnotation:
        """
        :param annotation_id: The annotation's identifier.
        :param image_id: The identifier of the image annotated.
        :param category: The category of the garment.
        :param box: The box around the garment.
        :param labels: The labels of the garment's keypoints.
        :return: The annotation of the garment, its hidden keypoints flagged as hidden.
        """
        return cls(
            id=annotation_id,
            image_id=image_id,
            category_id=category,
            bbox=[box.left, box.top, box.width, box.height],
            area=box.width * box.height,
            keypoints=[
                value
                for label in labels
                for value in (
                    (0.0, 0.0, 0)
                    if label.visibility is KeypointVisibility.OUTSIDE_IMAGE
                    else (label.x, label.y, int(label.visibility))
                )
            ],
            num_keypoints=sum(
                label.visibility is KeypointVisibility.VISIBLE for label in labels
            ),
        )


@dataclass(kw_only=True)
class CocoKeypointFile:
    """
    The COCO keypoint annotations of one split of the dataset.
    """

    images: list[CocoImage] = field(default_factory=list)
    """
    The images of the split.
    """

    annotations: list[CocoAnnotation] = field(default_factory=list)
    """
    The annotations of the images.
    """

    categories: list[CocoCategory] = field(
        default_factory=lambda: [
            CocoCategory.from_dataset_category(category=category)
            for category in DatasetCategory
        ]
    )
    """
    The categories annotated.
    """


# %% YOLO pose labels


@dataclass(kw_only=True)
class YoloPoseLabel:
    """
    The label of one garment in the YOLO pose format: its class, box and keypoints, each
    coordinate as a fraction of the image's size.
    """

    category: DatasetCategory
    """
    The category of the garment.
    """

    box: PixelBox
    """
    The box around the garment.
    """

    labels: list[KeypointLabel]
    """
    The labels of the garment's keypoints.
    """

    def to_line(self, *, image_width: int, image_height: int) -> str:
        """
        :param image_width: The image's width in pixels.
        :param image_height: The image's height in pixels.
        :return: The label's line: class, box centre and size, then x, y and visibility
            of each keypoint, with only visible keypoints labelled.
        """
        values = [
            (self.box.left + self.box.width / 2.0) / image_width,
            (self.box.top + self.box.height / 2.0) / image_height,
            self.box.width / image_width,
            self.box.height / image_height,
        ]
        for label in self.labels:
            if label.visibility is KeypointVisibility.VISIBLE:
                values += [label.x / image_width, label.y / image_height, 2]
            else:
                values += [0.0, 0.0, 0]
        class_index = self.category - 1
        return " ".join([str(class_index), *(f"{value:.6g}" for value in values)])


@dataclass(kw_only=True)
class UltralyticsPoseConfiguration:
    """
    The dataset configuration Ultralytics trains pose models from, named as Ultralytics
    names its keys.
    """

    path: str
    """
    The dataset's root directory.
    """

    train: str
    """
    The training images, relative to :attr:`path`.
    """

    val: str
    """
    The validation images, relative to :attr:`path`.
    """

    test: str
    """
    The test images, relative to :attr:`path`.
    """

    kpt_shape: list[int] = field(
        default_factory=lambda: [len(GarmentCategory.labelled_keypoints), 3]
    )
    """
    The number of keypoints and of values per keypoint.
    """

    flip_idx: list[int] = field(
        default_factory=lambda: [
            GarmentCategory.labelled_keypoints.index(keypoint.mirrored)
            for keypoint in GarmentCategory.labelled_keypoints
        ]
    )
    """
    For each keypoint, the index of the keypoint it becomes when the image is flipped
    horizontally: the same point on the other side.
    """

    names: dict[int, str] = field(
        default_factory=lambda: {
            category - 1: category.name.lower() for category in DatasetCategory
        }
    )
    """
    The name of each class, by class index.
    """

    kpt_oks_sigmas: list[float] = field(
        default_factory=lambda: [0.3] * len(GarmentCategory.labelled_keypoints)
    )
    """
    The tolerance of each keypoint, relative to the size of the object's box, that
    Ultralytics' keypoint loss and its keypoint similarity measure use.
    """

    kpt_names: dict[int, list[str]] = field(
        default_factory=lambda: {
            category - 1: [
                keypoint.value for keypoint in GarmentCategory.labelled_keypoints
            ]
            for category in DatasetCategory
        }
    )
    """
    The names of each class's keypoints, by class index.
    """


# %% how each image was made


@dataclass(kw_only=True)
class FoldRecord:
    """
    A fold made on the garment of an image.
    """

    kind: str
    """
    The kind of fold, a :class:`OneArmFoldKind` value.
    """

    side: str
    """
    The side of the garment the fold took, a :class:`Side` value.
    """

    line_point: list[float]
    """
    An (x, y) point on the fold line, in the garment's frame.
    """

    line_direction: list[float]
    """
    The (x, y) direction of the fold line; the part to its left was folded over.
    """

    turn_angle: float
    """
    How far the flap was turned about the fold line, in radians; :math:`\\pi` laid it
    flat.
    """

    flap_drift: list[float]
    """
    The (x, y) shift of the flap's far edge away from where turning it over laid it, in
    metres.
    """


@dataclass(kw_only=True)
class GenerationRecord:
    """
    How one image of the dataset was made, to filter or relabel the images later, for
    instance by fold sequence once a folding strategy is chosen.
    """

    image_id: int
    """
    The image's identifier, as in the COCO annotations.
    """

    split: str
    """
    The split the image belongs to.
    """

    file_name: str
    """
    The image's file, relative to its split's image directory.
    """

    garment: str
    """
    The FoldNet directory of the garment shown.
    """

    folds: list[FoldRecord]
    """
    The folds made on the garment, in order.
    """

    garment_texture: str
    """
    The style of the garment's texture, a :class:`TextureStyle` value.
    """

    printed: bool
    """
    Whether the garment carries a print on its front.
    """

    turned_over: bool
    """
    Whether the garment lies with its back up.
    """

    table_texture: str
    """
    The style of the table's texture, a :class:`TextureStyle` value.
    """

    world_T_camera: list[list[float]]
    """
    The 4x4 pose of the camera's optical frame on the table, row by row.
    """
