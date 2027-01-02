"""
Generates the synthetic T-shirt keypoint dataset: FoldNet T-shirts, flat or folded by
one arm, front or back up, on random tables among random things, rendered from the HSR's
head camera and labelled.

Run it as ``MUJOCO_GL=egl python -m experiments.garment_keypoint_dataset.generator --help``.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
from dataclasses import dataclass, field, replace
from enum import StrEnum
from pathlib import Path

import cv2
import numpy as np
import yaml

from krrood.patterns.path_enumeration import PathEnumeration
from experiments.garment_keypoint_dataset.appearance import (
    ChestPrinting,
    LightSampler,
    PrintGenerator,
    TextureGenerator,
    TextureStyle,
)
from experiments.garment_keypoint_dataset.dataset_files import (
    CocoAnnotation,
    DatasetCategory,
    CocoImage,
    CocoKeypointFile,
    FoldRecord,
    GenerationRecord,
    UltralyticsPoseConfiguration,
    YoloPoseLabel,
)
from experiments.garment_keypoint_dataset.folding import (
    FoldSampler,
    OneArmFoldSampler,
    OutlineDistortion,
    WrinkleField,
)
from experiments.garment_keypoint_dataset.exceptions import SceneGenerationFailed
from experiments.garment_keypoint_dataset.garment import FoldNetDownload, GarmentMesh
from experiments.garment_keypoint_dataset.labels import (
    KeypointLabeller,
    KeypointVisibility,
    PixelBox,
)
from experiments.garment_keypoint_dataset.rendering import MujocoSceneRenderer
from experiments.garment_keypoint_dataset.scene import (
    CameraPlacement,
    GarmentPlacement,
    HSRHeadCamera,
    SurroundingsSampler,
    TShirtScene,
)

# %% the dataset's layout


class DatasetSplit(StrEnum):
    """
    The splits of the dataset, which never share a T-shirt.
    """

    TRAIN = "train"
    VALIDATION = "val"
    TEST = "test"


class DatasetDirectory(PathEnumeration):
    """
    The directories of the dataset, each holding one subdirectory per split.
    """

    IMAGES = Path("images")
    LABELS = Path("labels")


class DatasetFile(PathEnumeration):
    """
    The files at the dataset's root.
    """

    ULTRALYTICS_CONFIGURATION = Path("dataset.yaml")
    GENERATION_RECORDS = Path("generation_records.jsonl")
    ANNOTATIONS_DIRECTORY = Path("annotations")


# %% the generator


@dataclass(kw_only=True)
class GeneratedImageCounts:
    """
    How many images the generator wrote to each split.
    """

    counts: dict[DatasetSplit, int] = field(
        default_factory=lambda: {split: 0 for split in DatasetSplit}
    )
    """
    The number of images in each split.
    """


@dataclass(kw_only=True)
class TShirtKeypointDatasetGenerator:
    """
    Renders images of T-shirts, flat or folded, lying on tables, and writes them with
    their keypoint labels in the COCO keypoint and YOLO pose formats.
    """

    garment_directories: list[Path]
    """
    The FoldNet T-shirt directories to draw shirts from.
    """

    output_directory: Path
    """
    The directory the dataset is written to.
    """

    image_count: int = 2000
    """
    How many images to generate across all splits.
    """

    validation_fraction: float = 0.1
    """
    The fraction of T-shirts, and of images, in the validation split.
    """

    test_fraction: float = 0.1
    """
    The fraction of T-shirts, and of images, in the test split.
    """

    seed: int = 0
    """
    The seed of the randomness, so that a dataset can be generated again.
    """

    minimum_visible_keypoints: int = 2
    """
    The fewest visible keypoints a scene must show to be kept.
    """

    attempts_per_image: int = 10
    """
    How many scenes are tried per image before the generator gives up.
    """

    garment_thickness: float = 0.004
    """
    How thick a T-shirt lying flat is, both layers of cloth together, in metres.
    """

    plain_garment_probability: float = 0.4
    """
    The probability that a T-shirt is of one color, before the other styles share the
    rest alike.
    """

    print_probability: float = 0.5
    """
    The probability that a T-shirt carries a print on its front.
    """

    turn_over_probability: float = 0.5
    """
    The probability that a T-shirt lies with its back up.
    """

    maximum_outline_shift: float = 0.03
    """
    The most, in metres, that a T-shirt's cloth is pulled out of its sewn shape.
    """

    maximum_folded_outline_shift: float = 0.0
    """
    The most, in metres, that a T-shirt's cloth is shifted across the table once it is
    folded, every layer at a point alike, so that its folds lie unevenly.
    """

    maximum_wrinkle_height: float = 0.02
    """
    The most, in metres, that wrinkles raise a T-shirt's cloth.
    """

    wrinkle_wavelength_range: tuple[float, float] = (0.03, 0.25)
    """
    The shortest and longest wavelength of a T-shirt's wrinkles, in metres.
    """

    wrinkle_wave_count: int = 6
    """
    How many waves make up a T-shirt's wrinkles.
    """

    camera: HSRHeadCamera = field(default_factory=HSRHeadCamera)
    """
    The camera the images are rendered from.
    """

    fold_sampler: FoldSampler = field(default_factory=OneArmFoldSampler)
    """
    Chooses the folds of each garment.
    """

    garment_placement: GarmentPlacement = field(default_factory=GarmentPlacement)
    """
    Lays each T-shirt on the table.
    """

    camera_placement: CameraPlacement = field(default_factory=CameraPlacement)
    """
    Places the camera for each image.
    """

    surroundings: SurroundingsSampler = field(default_factory=SurroundingsSampler)
    """
    Places the table under each T-shirt and the things around it.
    """

    print_generator: PrintGenerator = field(default_factory=PrintGenerator)
    """
    Draws the prints on the T-shirts' fronts.
    """

    chest_printing: ChestPrinting = field(default_factory=ChestPrinting)
    """
    Prints the prints onto the T-shirts' textures.
    """

    textures: TextureGenerator = field(default_factory=TextureGenerator)
    """
    Draws the textures of shirts and tables.
    """

    light_sampler: LightSampler = field(default_factory=LightSampler)
    """
    Places the lights of each scene.
    """

    renderer: MujocoSceneRenderer = field(default_factory=MujocoSceneRenderer)
    """
    Renders each scene.
    """

    labeller: KeypointLabeller = field(default_factory=KeypointLabeller)
    """
    Labels the keypoints in each rendered frame.
    """

    def generate(self) -> GeneratedImageCounts:
        """
        Write the dataset to :attr:`output_directory`.

        :return: How many images each split got.
        :raises SceneGenerationFailed: If no scene showing a T-shirt was found within
            :attr:`attempts_per_image` attempts.
        """
        random = np.random.default_rng(self.seed)
        garments_by_split = self.garments_by_split(random=random)
        resolution = self.camera.camera_model.resolution
        counts = GeneratedImageCounts()
        records = []
        image_id = 0
        for split, garment_directories in garments_by_split.items():
            coco = CocoKeypointFile()
            for directory in (DatasetDirectory.IMAGES, DatasetDirectory.LABELS):
                (self.output_directory / directory / split).mkdir(
                    parents=True, exist_ok=True
                )
            garments = {
                directory: GarmentMesh.from_foldnet_directory(
                    directory=directory
                ).flattened(thickness=self.garment_thickness)
                for directory in garment_directories
            }
            for _ in range(self.image_count_of_split(split=split, garments=garments)):
                image_id += 1
                file_name = f"{image_id:06d}.png"
                record = self.write_image(
                    image_id=image_id,
                    split=split,
                    file_name=file_name,
                    garments=garments,
                    coco=coco,
                    random=random,
                )
                records.append(record)
                coco.images.append(
                    CocoImage(
                        id=image_id,
                        file_name=file_name,
                        width=resolution.width,
                        height=resolution.height,
                    )
                )
                counts.counts[split] += 1
            annotations_directory = (
                self.output_directory / DatasetFile.ANNOTATIONS_DIRECTORY
            )
            annotations_directory.mkdir(parents=True, exist_ok=True)
            (annotations_directory / f"{split}.json").write_text(
                json.dumps(dataclasses.asdict(coco))
            )
        self.write_dataset_files(records=records)
        return counts

    def garments_by_split(
        self, *, random: np.random.Generator
    ) -> dict[DatasetSplit, list[Path]]:
        """
        :param random: The source of randomness.
        :return: The T-shirt directories of each split, shuffled and divided by
            :attr:`validation_fraction` and :attr:`test_fraction`.
        """
        directories = [
            self.garment_directories[index]
            for index in random.permutation(len(self.garment_directories))
        ]
        test_count = int(round(self.test_fraction * len(directories)))
        validation_count = int(round(self.validation_fraction * len(directories)))
        return {
            DatasetSplit.TEST: directories[:test_count],
            DatasetSplit.VALIDATION: directories[
                test_count : test_count + validation_count
            ],
            DatasetSplit.TRAIN: directories[test_count + validation_count :],
        }

    def image_count_of_split(
        self, *, split: DatasetSplit, garments: dict[Path, GarmentMesh]
    ) -> int:
        """
        :param split: A split of the dataset.
        :param garments: The T-shirts of the split.
        :return: How many images the split gets: none without T-shirts, otherwise its
            fraction of :attr:`image_count`.
        """
        if len(garments) == 0:
            return 0
        fractions = {
            DatasetSplit.VALIDATION: self.validation_fraction,
            DatasetSplit.TEST: self.test_fraction,
            DatasetSplit.TRAIN: 1.0 - self.validation_fraction - self.test_fraction,
        }
        return int(round(fractions[split] * self.image_count))

    def write_image(
        self,
        *,
        image_id: int,
        split: DatasetSplit,
        file_name: str,
        garments: dict[Path, GarmentMesh],
        coco: CocoKeypointFile,
        random: np.random.Generator,
    ) -> GenerationRecord:
        """
        Render a random scene of one of the T-shirts and write its image and labels.

        :param image_id: The image's identifier.
        :param split: The split the image belongs to.
        :param file_name: The image's file name.
        :param garments: The T-shirts to choose from.
        :param coco: The split's COCO annotations, which the image's annotation is added
            to.
        :param random: The source of randomness.
        :return: How the image was made.
        :raises SceneGenerationFailed: If no scene showed enough of a T-shirt within
            :attr:`attempts_per_image` attempts.
        """
        resolution = self.camera.camera_model.resolution
        for _ in range(self.attempts_per_image):
            directory = list(garments)[int(random.integers(len(garments)))]
            flat = garments[directory]
            garment_style = self.garment_texture_style(garment=flat, random=random)
            garment_texture = self.garment_texture(
                garment=flat, style=garment_style, random=random
            )
            printed = (
                bool(random.random() < self.print_probability)
                and flat.category.has_chest
            )
            if printed:
                garment_texture = self.chest_printing.printed_texture(
                    texture=garment_texture,
                    garment=flat,
                    garment_print=self.print_generator.garment_print(random=random),
                    random=random,
                )
            turned_over = bool(random.random() < self.turn_over_probability)
            if turned_over:
                flat = flat.turned_over()
            flat = OutlineDistortion.random(
                random=random, maximum_shift=self.maximum_outline_shift
            ).distort(garment=flat)
            folded = self.fold_sampler.fold(garment=flat, random=random)
            if self.maximum_folded_outline_shift > 0.0:
                folded = replace(
                    folded,
                    garment=OutlineDistortion.random(
                        random=random, maximum_shift=self.maximum_folded_outline_shift
                    ).distort(garment=folded.garment),
                )
            garment = self.garment_placement.place(
                garment=WrinkleField.random(
                    random=random,
                    wave_count=self.wrinkle_wave_count,
                    maximum_height=self.maximum_wrinkle_height,
                    wavelength_range=self.wrinkle_wavelength_range,
                ).wrinkle(garment=folded.garment),
                random=random,
            )
            table_style, floor_style = (
                TextureStyle(
                    random.choice(
                        [
                            style
                            for style in TextureStyle
                            if style is not TextureStyle.GARMENT_TEXTURE
                        ]
                    )
                )
                for _ in range(2)
            )
            table = self.surroundings.table(garment=garment, random=random)
            scene = TShirtScene(
                garment=garment,
                garment_texture=garment_texture,
                table_texture=self.textures.texture(style=table_style, random=random),
                lights=self.light_sampler.lights(random=random),
                camera_model=self.camera.camera_model,
                world_T_camera=self.camera_placement.world_T_camera(
                    garment=garment, random=random
                ),
                table=table,
                floor_texture=self.textures.texture(style=floor_style, random=random),
                distractors=self.surroundings.distractors(
                    garment=garment, table=table, random=random
                ),
            )
            frame = self.renderer.render(scene=scene)
            box = PixelBox.from_mask(mask=frame.garment_mask)
            labels = self.labeller.labels(scene=scene, frame=frame)
            visible = sum(
                label.visibility is KeypointVisibility.VISIBLE for label in labels
            )
            if box is None or visible < self.minimum_visible_keypoints:
                continue
            category = DatasetCategory.from_garment_category(category=flat.category)
            cv2.imwrite(
                str(
                    self.output_directory / DatasetDirectory.IMAGES / split / file_name
                ),
                cv2.cvtColor(frame.color, cv2.COLOR_RGB2BGR),
            )
            (
                self.output_directory
                / DatasetDirectory.LABELS
                / split
                / Path(file_name).with_suffix(".txt")
            ).write_text(
                YoloPoseLabel(category=category, box=box, labels=labels).to_line(
                    image_width=resolution.width, image_height=resolution.height
                )
                + "\n"
            )
            coco.annotations.append(
                CocoAnnotation.from_labels(
                    annotation_id=image_id,
                    image_id=image_id,
                    category=category,
                    box=box,
                    labels=labels,
                )
            )
            return GenerationRecord(
                image_id=image_id,
                split=split,
                file_name=file_name,
                garment=str(directory),
                folds=[
                    FoldRecord(
                        kind=fold.kind,
                        side=fold.side,
                        line_point=fold.line.point.tolist(),
                        line_direction=fold.line.direction.tolist(),
                        turn_angle=fold.turn_angle,
                        flap_drift=fold.flap_drift.tolist(),
                    )
                    for fold in folded.folds
                ],
                garment_texture=garment_style,
                printed=printed,
                turned_over=turned_over,
                table_texture=table_style,
                world_T_camera=scene.world_T_camera.tolist(),
            )
        raise SceneGenerationFailed(attempts=self.attempts_per_image)

    def garment_texture_style(
        self, *, garment: GarmentMesh, random: np.random.Generator
    ) -> TextureStyle:
        """
        :param garment: A garment.
        :param random: The source of randomness.
        :return: A random texture style for the garment, :attr:`TextureStyle.SOLID` with
            :attr:`plain_garment_probability`, its own texture only if it has one.
        """
        if random.random() < self.plain_garment_probability:
            return TextureStyle.SOLID
        return TextureStyle(
            random.choice(
                [
                    style
                    for style in TextureStyle
                    if style is not TextureStyle.GARMENT_TEXTURE
                    or garment.texture_file is not None
                ]
            )
        )

    def garment_texture(
        self, *, garment: GarmentMesh, style: TextureStyle, random: np.random.Generator
    ) -> np.ndarray:
        """
        :param garment: A garment.
        :param style: The style of the garment's texture.
        :param random: The source of randomness.
        :return: The garment's RGB texture: its own for
            :attr:`TextureStyle.GARMENT_TEXTURE`, its rows turned to the order MuJoCo
            reads the texture coordinate v in, otherwise a drawn one.
        """
        if style is not TextureStyle.GARMENT_TEXTURE:
            return self.textures.texture(style=style, random=random)
        return cv2.flip(
            cv2.cvtColor(cv2.imread(str(garment.texture_file)), cv2.COLOR_BGR2RGB), 0
        )

    def write_dataset_files(self, *, records: list[GenerationRecord]) -> None:
        """
        Write the Ultralytics configuration and the records of how each image was made.

        :param records: The record of every image.
        """
        configuration = UltralyticsPoseConfiguration(
            path=str(self.output_directory.resolve()),
            train=str(DatasetDirectory.IMAGES / DatasetSplit.TRAIN),
            val=str(DatasetDirectory.IMAGES / DatasetSplit.VALIDATION),
            test=str(DatasetDirectory.IMAGES / DatasetSplit.TEST),
        )
        (self.output_directory / DatasetFile.ULTRALYTICS_CONFIGURATION).write_text(
            yaml.safe_dump(dataclasses.asdict(configuration), sort_keys=False)
        )
        (self.output_directory / DatasetFile.GENERATION_RECORDS).write_text(
            "".join(json.dumps(dataclasses.asdict(record)) + "\n" for record in records)
        )


# %% the command line


class GeneratorOption(StrEnum):
    """
    The options of the generator's command line.
    """

    FOLDNET_DIRECTORY = "--foldnet-directory"
    OUTPUT_DIRECTORY = "--output-directory"
    DOWNLOAD = "--download"
    IMAGES = "--images"
    SEED = "--seed"


def main() -> None:
    """
    Generate the dataset from the command line, downloading FoldNet T-shirts first if
    asked to.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        GeneratorOption.FOLDNET_DIRECTORY,
        type=Path,
        required=True,
        help="Directory holding FoldNet, laid out as its Hugging Face repository.",
    )
    parser.add_argument(
        GeneratorOption.OUTPUT_DIRECTORY,
        type=Path,
        required=True,
        help="Directory to write the dataset to.",
    )
    parser.add_argument(
        GeneratorOption.DOWNLOAD,
        type=int,
        default=0,
        help="Download the first this many FoldNet T-shirts before generating.",
    )
    parser.add_argument(GeneratorOption.IMAGES, type=int, default=2000)
    parser.add_argument(GeneratorOption.SEED, type=int, default=0)
    arguments = parser.parse_args()
    download = FoldNetDownload()
    if arguments.download > 0:
        download.download_tshirts(
            count=arguments.download, directory=arguments.foldnet_directory
        )
    garment_directories = sorted(
        directory
        for directory in (
            arguments.foldnet_directory / download.category_directory
        ).iterdir()
        if directory.is_dir()
    )
    counts = TShirtKeypointDatasetGenerator(
        garment_directories=garment_directories,
        output_directory=arguments.output_directory,
        image_count=arguments.images,
        seed=arguments.seed,
    ).generate()
    print({split.value: count for split, count in counts.counts.items()})


if __name__ == "__main__":
    main()
