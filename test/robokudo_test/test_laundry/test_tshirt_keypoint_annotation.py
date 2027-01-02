"""
Tests for finding the keypoints of detected T-shirts, placing them on the surface the
shirts lie on, answering a query with them and recording them in the semantic digital
twin.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
import numpy.typing as npt
import open3d
import pytest
from robokudo.annotators.laundry.cloth_edges import ClothEdgeAnnotator
from robokudo.annotators.laundry.exceptions import KeypointModelMismatch
from robokudo.annotators.laundry.tshirt_keypoint_estimator import (
    TShirtKeypointEstimator,
    TShirtKeypointPixels,
)
from robokudo.annotators.laundry.tshirt_keypoints import TShirtKeypointAnnotator
from robokudo.annotators.open_vocabulary_object_detection_annotator import (
    OpenVocabularyObjectDetectionAnnotator,
)
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.annotators.query import GenerateQueryResult
from robokudo.cas import CAS, CASViews
from robokudo.descriptors.analysis_engines.subtree_tshirt_keypoints import Subtree
from robokudo.exceptions import PlaneModelMissing
from robokudo.types.annotation import Classification, Plane
from robokudo.types.cv import Rect
from robokudo.types.scene import ObjectHypothesis
from robokudo.types.tshirt_keypoints import (
    GarmentKeypoint,
    GarmentPart,
    Side,
    TShirtClassName,
    TShirtKeypointAnnotation,
)
from robokudo.utils.annotation_conversion import TShirtKeypoints2ODConverter
from robokudo_msgs.msg import ObjectDesignator
from semantic_digital_twin.semantic_annotations.semantic_annotations import Table
from semantic_digital_twin.world import World
from transformers import (
    Owlv2ForObjectDetection,
    Owlv2Processor,
    VitPoseBackboneConfig,
    VitPoseConfig,
    VitPoseForPoseEstimation,
)

from ..dataset.annotator_pipeline import place_in_pipeline
from ..dataset.cloth_on_table import ClothOnTableScene
from ..dataset.table_in_world import SquareTableInWorld

pytestmark = pytest.mark.usefixtures("annotator_output_buffer")

# %% an estimator with known answers


@dataclass(kw_only=True)
class FixedKeypointEstimator(TShirtKeypointEstimator):
    """
    Estimates the same pixels for every region, and remembers the regions it was given,
    without running its model.
    """

    estimate_to_return: TShirtKeypointPixels
    """
    The pixels estimated for every region.
    """

    regions: list[Rect] = field(default_factory=list)
    """
    The regions the estimator was asked about, in order.
    """

    def estimate(
        self, *, image: npt.NDArray[np.uint8], region: Rect
    ) -> TShirtKeypointPixels:
        """
        :meth:`TShirtKeypointEstimator.estimate`, answering with
        :attr:`estimate_to_return` and remembering the region.
        """
        self.regions.append(region)
        return self.estimate_to_return


def pixels_with(
    *, pixel: tuple[float, float], confidence: float
) -> TShirtKeypointPixels:
    """
    :return: Every keypoint at the same pixel, with the same confidence.
    """
    keypoint_count = len(GarmentKeypoint)
    return TShirtKeypointPixels(
        pixels=np.tile(np.array(pixel, dtype=np.float64), (keypoint_count, 1)),
        confidences=np.full(keypoint_count, confidence),
    )


# %% fixtures


@pytest.fixture
def scene(perception_world: World) -> ClothOnTableScene:
    """
    :return: A cloth on a table seen from one metre above, posed in RoboKudo's world.
    """
    return ClothOnTableScene(world_frame=perception_world.root)


@pytest.fixture
def table_plane() -> Plane:
    """
    :return: The table's surface in the camera's optical frame, one metre ahead of it.
    """
    return Plane(model=[0.0, 0.0, 1.0, -1.0])


@pytest.fixture
def cas(scene: ClothOnTableScene, table_plane: Plane) -> CAS:
    """
    :return: A CAS holding the scene's camera frame and the table's plane.
    """
    cas = scene.cas()
    cas.annotations.append(table_plane)
    return cas


@pytest.fixture
def t_shirt_hypothesis(scene: ClothOnTableScene, cas: CAS) -> ObjectHypothesis:
    """
    :return: The cloth, detected as a T-shirt.
    """
    hypothesis = ObjectHypothesis()
    hypothesis.roi.roi = scene.cloth_region
    hypothesis.annotations.append(
        Classification(classname=TShirtClassName.T_SHIRT, confidence=0.9)
    )
    cas.annotations.append(hypothesis)
    return hypothesis


def keypoint_annotator(
    *, estimate: TShirtKeypointPixels, cloth_thickness: float = 0.001
) -> TShirtKeypointAnnotator:
    """
    :return: A keypoint annotator whose estimator answers with the given pixels.
    """
    descriptor = TShirtKeypointAnnotator.descriptor_type()
    descriptor.parameters.cloth_thickness = cloth_thickness
    return TShirtKeypointAnnotator(
        estimator=FixedKeypointEstimator(
            model=small_untrained_keypoint_model(), estimate_to_return=estimate
        ),
        descriptor=descriptor,
    )


def annotate_keypoints(
    *, annotator: TShirtKeypointAnnotator, cas: CAS, world: World | None = None
) -> list[TShirtKeypointAnnotation]:
    """
    :param world: The world the annotator's pipeline perceives into, an empty one if
        ``None``.
    :return: The keypoint annotations of every hypothesis after the annotator ran.
    """
    place_in_pipeline(annotator, cas, world=world)
    annotator.compute()
    return [
        annotation
        for hypothesis in cas.filter_annotations_by_type(
            type_to_include=ObjectHypothesis
        )
        for annotation in CAS.filter_by_type(
            type_to_include=TShirtKeypointAnnotation, input_list=hypothesis.annotations
        )
    ]


# %% placing the keypoints on the surface


def test_a_keypoint_at_the_image_center_lies_on_the_table_below_the_camera(
    cas: CAS, t_shirt_hypothesis: ObjectHypothesis, scene: ClothOnTableScene
) -> None:
    """
    The camera looks straight down from one metre, so its central ray meets the table
    right below it, and the keypoint lies the cloth's thickness above the table.
    """
    principal_point = scene.camera_model.principal_point
    annotator = keypoint_annotator(
        estimate=pixels_with(
            pixel=(float(principal_point.x), float(principal_point.y)), confidence=0.9
        ),
        cloth_thickness=0.001,
    )

    [annotation] = annotate_keypoints(annotator=annotator, cas=cas)

    for detected in annotation.keypoints:
        assert np.allclose(
            detected.position.point.to_np()[:3], [0.0, 0.0, 0.001], atol=1e-9
        )


def test_a_keypoint_off_the_image_center_lies_where_its_ray_meets_the_table(
    cas: CAS, t_shirt_hypothesis: ObjectHypothesis, scene: ClothOnTableScene
) -> None:
    """
    A pixel half a focal length right of the image center is seen along a ray that meets
    the table, raised by the cloth's thickness, half its depth to the right.
    """
    principal_point = scene.camera_model.principal_point
    focal_length = scene.camera_model.focal_length_x
    height = 0.001
    annotator = keypoint_annotator(
        estimate=pixels_with(
            pixel=(
                float(principal_point.x) + focal_length / 2,
                float(principal_point.y),
            ),
            confidence=0.9,
        ),
        cloth_thickness=height,
    )

    [annotation] = annotate_keypoints(annotator=annotator, cas=cas)

    depth = scene.table_depth / 1000 - height
    assert np.allclose(
        annotation.keypoints[0].position.point.to_np()[:3],
        [depth / 2, 0.0, height],
        atol=1e-9,
    )


def test_the_keypoints_keep_their_order_and_the_estimators_confidence(
    cas: CAS, t_shirt_hypothesis: ObjectHypothesis
) -> None:
    """
    Every keypoint the estimator is sure enough of is annotated once, in the order of
    the keypoints, with the confidence the estimator gave it.
    """
    estimate = pixels_with(pixel=(120.0, 130.0), confidence=0.8)
    annotator = keypoint_annotator(estimate=estimate)

    [annotation] = annotate_keypoints(annotator=annotator, cas=cas)

    assert [detected.position.keypoint for detected in annotation.keypoints] == list(
        GarmentKeypoint
    )
    assert [detected.position.confidence for detected in annotation.keypoints] == list(
        estimate.confidences
    )


def test_keypoints_the_estimator_is_not_sure_of_are_left_out(
    cas: CAS, t_shirt_hypothesis: ObjectHypothesis
) -> None:
    """
    A keypoint below the least confidence is likely hidden, and is not annotated.
    """
    annotator = keypoint_annotator(
        estimate=pixels_with(pixel=(120.0, 130.0), confidence=0.8)
    )
    annotator.estimator.estimate_to_return.confidences[0] = (
        annotator.descriptor.parameters.minimum_confidence / 2
    )

    [annotation] = annotate_keypoints(annotator=annotator, cas=cas)

    assert GarmentKeypoint.SHOULDER_LEFT not in [
        detected.position.keypoint for detected in annotation.keypoints
    ]


def test_the_estimator_is_asked_about_the_t_shirts_region(
    cas: CAS, t_shirt_hypothesis: ObjectHypothesis
) -> None:
    """
    The keypoints are estimated in the region the T-shirt was detected in.
    """
    annotator = keypoint_annotator(
        estimate=pixels_with(pixel=(120.0, 130.0), confidence=0.8)
    )

    annotate_keypoints(annotator=annotator, cas=cas)

    assert annotator.estimator.regions == [t_shirt_hypothesis.roi.roi]


def test_objects_not_detected_as_t_shirts_get_no_keypoints(
    cas: CAS, scene: ClothOnTableScene
) -> None:
    """
    Only hypotheses classified as T-shirts are annotated with keypoints.
    """
    hypothesis = ObjectHypothesis()
    hypothesis.roi.roi = scene.cloth_region
    hypothesis.annotations.append(Classification(classname="cup", confidence=0.9))
    cas.annotations.append(hypothesis)
    annotator = keypoint_annotator(
        estimate=pixels_with(pixel=(120.0, 130.0), confidence=0.8)
    )

    assert annotate_keypoints(annotator=annotator, cas=cas) == []


def test_keypoints_need_a_detected_surface(
    scene: ClothOnTableScene, t_shirt_hypothesis: ObjectHypothesis
) -> None:
    """
    Without a plane there is no surface to place the keypoints on.
    """
    cas = scene.cas()
    cas.annotations.append(t_shirt_hypothesis)
    annotator = keypoint_annotator(
        estimate=pixels_with(pixel=(120.0, 130.0), confidence=0.8)
    )
    place_in_pipeline(annotator, cas)

    with pytest.raises(PlaneModelMissing):
        annotator.compute()


# %% placing the keypoints of a T-shirt hanging over the table's edges


@pytest.fixture
def table_under_the_t_shirt(perception_world: World) -> Table:
    """
    :return: A table whose top lies under the middle of the cloth, but not under its
        edges, so the cloth hangs over the table's edges.
    """
    return SquareTableInWorld(center_x=0.5, center_y=-0.5, edge_length=0.4).spawn(
        world=perception_world
    )


@pytest.mark.usefixtures("t_shirt_hypothesis", "table_under_the_t_shirt")
def test_a_keypoint_over_the_table_lies_on_it(
    cas: CAS, perception_world: World
) -> None:
    """
    The ray through the cloth's middle meets the table's top.
    """
    height = 0.001
    annotator = keypoint_annotator(
        estimate=pixels_with(pixel=(150.0, 150.0), confidence=0.9),
        cloth_thickness=height,
    )

    [annotation] = annotate_keypoints(
        annotator=annotator, cas=cas, world=perception_world
    )

    depth = 1.0 - height
    assert np.allclose(
        annotation.keypoints[0].position.point.to_np()[:3],
        [depth / 2, -depth / 2, height],
        atol=1e-9,
    )


@pytest.mark.usefixtures("t_shirt_hypothesis", "table_under_the_t_shirt")
def test_a_keypoint_beyond_the_tables_edge_lies_on_the_cloth_hanging_down(
    cas: CAS, perception_world: World
) -> None:
    """
    The ray through a pixel left of the table passes its edge and meets the cloth
    hanging straight down from it, the cloth's thickness out from the table's side.
    """
    thickness = 0.001
    annotator = keypoint_annotator(
        estimate=pixels_with(pixel=(120.0, 130.0), confidence=0.9),
        cloth_thickness=thickness,
    )

    [annotation] = annotate_keypoints(
        annotator=annotator, cas=cas, world=perception_world
    )

    ray_length = (0.3 - thickness) / 0.2
    assert np.allclose(
        annotation.keypoints[0].position.point.to_np()[:3],
        [0.3 - thickness, -0.3 * ray_length, 1.0 - ray_length],
        atol=1e-9,
    )


@pytest.mark.usefixtures("t_shirt_hypothesis", "table_under_the_t_shirt")
def test_a_keypoint_beyond_a_side_the_camera_cannot_see_is_left_out(
    cas: CAS, perception_world: World
) -> None:
    """
    Right of the table the ray only meets its far side above the table, where no cloth
    hangs.
    """
    annotator = keypoint_annotator(
        estimate=pixels_with(pixel=(190.0, 150.0), confidence=0.9)
    )

    [annotation] = annotate_keypoints(
        annotator=annotator, cas=cas, world=perception_world
    )

    assert annotation.keypoints == []


@pytest.mark.usefixtures("t_shirt_hypothesis")
def test_a_table_not_under_the_t_shirt_does_not_bound_its_surface(
    cas: CAS, perception_world: World
) -> None:
    """
    Without a table under the cloth's middle, the surface extends without end.
    """
    SquareTableInWorld(center_x=-0.5, center_y=0.5, edge_length=0.4).spawn(
        world=perception_world
    )
    height = 0.001
    annotator = keypoint_annotator(
        estimate=pixels_with(pixel=(120.0, 130.0), confidence=0.9),
        cloth_thickness=height,
    )

    [annotation] = annotate_keypoints(
        annotator=annotator, cas=cas, world=perception_world
    )

    depth = 1.0 - height
    assert np.allclose(
        annotation.keypoints[0].position.point.to_np()[:3],
        [0.2 * depth, -0.3 * depth, height],
        atol=1e-9,
    )


# %% showing the keypoints


@pytest.mark.usefixtures("t_shirt_hypothesis")
def test_the_keypoints_are_marked_in_the_color_image(cas: CAS) -> None:
    """
    Each keypoint is drawn into the color image in the keypoint marker's color.
    """
    annotator = keypoint_annotator(
        estimate=pixels_with(pixel=(150.0, 150.0), confidence=0.9)
    )

    annotate_keypoints(annotator=annotator, cas=cas)

    red, green, blue = annotator.keypoint_marker_color.to_red_green_blue()
    marker_bgr = np.round(np.array([blue, green, red]) * np.iinfo(np.uint8).max)
    image = annotator.get_annotator_output_struct().image
    assert (image[150, 150] == marker_bgr).all()


@pytest.mark.usefixtures("t_shirt_hypothesis")
def test_each_keypoint_is_shown_as_a_sphere_in_the_point_cloud(cas: CAS) -> None:
    """
    The spheres are centered on the keypoints, in the camera's optical frame the cloud
    is given in.
    """
    cloud = open3d.geometry.PointCloud()
    cas.set_ref(view_name=CASViews.CLOUD, value=cloud)
    annotator = keypoint_annotator(
        estimate=pixels_with(pixel=(150.0, 150.0), confidence=0.9)
    )

    [annotation] = annotate_keypoints(annotator=annotator, cas=cas)

    shown = [
        geometry["geometry"]
        for geometry in annotator.get_annotator_output_struct().geometries
    ]
    spheres = [
        geometry
        for geometry in shown
        if isinstance(geometry, open3d.geometry.TriangleMesh)
    ]
    camera_T_world = np.linalg.inv(cas.camera_observation.world_T_camera.to_np())
    assert cloud in shown
    assert len(spheres) == len(annotation.keypoints)
    for sphere, detected in zip(spheres, annotation.keypoints):
        assert np.allclose(
            np.asarray(sphere.vertices).mean(axis=0),
            (camera_T_world @ detected.position.point.to_np())[:3],
        )
        assert np.allclose(
            np.asarray(sphere.vertex_colors),
            annotator.keypoint_marker_color.to_red_green_blue(),
        )


# %% the surface plane


def test_a_ray_running_alongside_the_plane_never_meets_it(table_plane: Plane) -> None:
    """
    A ray parallel to the plane stays at the camera's height above it.
    """
    assert (
        table_plane.point_on_ray(direction=np.array([1.0, 0.0, 0.0]), height=0.001)
        is None
    )


def test_a_ray_pointing_away_from_the_plane_never_meets_it(table_plane: Plane) -> None:
    """
    A ray rising away from the plane only gets further from it.
    """
    assert (
        table_plane.point_on_ray(direction=np.array([0.0, 0.0, -1.0]), height=0.001)
        is None
    )


# %% naming the sides


def test_mirroring_gives_each_pixel_to_the_keypoint_on_the_other_side() -> None:
    """
    The pixel of the left shoulder becomes the pixel of the right shoulder.
    """
    keypoints = list(GarmentKeypoint)
    estimate = TShirtKeypointPixels(
        pixels=np.arange(2 * len(keypoints), dtype=np.float64).reshape(-1, 2),
        confidences=np.arange(len(keypoints), dtype=np.float64),
    )

    mirrored = estimate.mirrored

    assert np.array_equal(
        mirrored.pixels[keypoints.index(GarmentKeypoint.SHOULDER_RIGHT)],
        estimate.pixels[keypoints.index(GarmentKeypoint.SHOULDER_LEFT)],
    )


def sides_apart(*, left: tuple[float, float]) -> TShirtKeypointPixels:
    """
    :return: Every left keypoint at the given pixel and every right one at the image
        origin.
    """
    return TShirtKeypointPixels(
        pixels=np.array(
            [
                left if keypoint.side is Side.LEFT else (0.0, 0.0)
                for keypoint in GarmentKeypoint
            ],
            dtype=np.float64,
        ),
        confidences=np.ones(len(GarmentKeypoint)),
    )


def test_the_side_towards_the_bottom_left_keeps_its_name_left() -> None:
    """
    Keypoints named left that lie towards the image's bottom-left stay named left.
    """
    estimate = sides_apart(left=(-10.0, 10.0))

    assert estimate.left_towards_bottom_left(minimum_confidence=0.5) is estimate


def test_the_side_towards_the_top_right_is_renamed_right() -> None:
    """
    Keypoints named left that lie towards the image's top-right are given to the right
    side, as the aRTF Clothes dataset names them.
    """
    estimate = sides_apart(left=(10.0, -10.0))

    renamed = estimate.left_towards_bottom_left(minimum_confidence=0.5)

    assert np.array_equal(renamed.pixels, estimate.mirrored.pixels)


def test_keypoints_the_estimator_is_not_sure_of_do_not_name_the_sides() -> None:
    """
    Unconfident keypoints named left lying towards the image's top-right leave the names
    as they are.
    """
    estimate = sides_apart(left=(10.0, -10.0))
    unconfident = TShirtKeypointPixels(
        pixels=estimate.pixels, confidences=np.zeros(len(GarmentKeypoint))
    )

    assert unconfident.left_towards_bottom_left(minimum_confidence=0.5) is unconfident


def test_the_trousers_name_the_sides_when_the_top_shows_none() -> None:
    """
    With no confident keypoint of the top, the trousers' left keypoints lying towards
    the image's top-right have the sides renamed.
    """
    estimate = sides_apart(left=(10.0, -10.0))
    trousers_only = TShirtKeypointPixels(
        pixels=estimate.pixels,
        confidences=np.array(
            [
                float(keypoint.garment_part is GarmentPart.TROUSERS)
                for keypoint in GarmentKeypoint
            ]
        ),
    )

    renamed = trousers_only.left_towards_bottom_left(minimum_confidence=0.5)

    assert np.array_equal(renamed.pixels, trousers_only.mirrored.pixels)


# %% the ViTPose estimator


def small_untrained_keypoint_model() -> VitPoseForPoseEstimation:
    """
    :return: A small, untrained ViTPose model that sees 64 by 48 pixel crops.
    """
    configuration = VitPoseConfig(
        backbone_config=VitPoseBackboneConfig(
            image_size=[64, 48],
            patch_size=[16, 16],
            hidden_size=32,
            num_hidden_layers=1,
            num_attention_heads=2,
            mlp_ratio=2,
            out_indices=[1],
        ),
        num_labels=len(GarmentKeypoint),
    )
    return VitPoseForPoseEstimation(configuration).eval()


@pytest.fixture
def vitpose_estimator() -> TShirtKeypointEstimator:
    """
    :return: An estimator with :func:`small_untrained_keypoint_model`.
    """
    return TShirtKeypointEstimator(model=small_untrained_keypoint_model())


def test_the_crop_is_centered_on_the_region(
    vitpose_estimator: TShirtKeypointEstimator,
) -> None:
    """
    The middle of the region lands in the middle of the crop.
    """
    height, width = vitpose_estimator.input_size
    transform = vitpose_estimator.crop_transform(
        region=Rect.from_corner_points(x1=40, y1=60, x2=140, y2=110), mirror=False
    )

    assert np.allclose(transform @ [90.0, 85.0, 1.0], [width / 2, height / 2])


def test_the_padded_region_fills_the_crops_width(
    vitpose_estimator: TShirtKeypointEstimator,
) -> None:
    """
    A region wider than the crop's aspect ratio, padded, spans the crop from side to
    side.
    """
    _, width = vitpose_estimator.input_size
    region = Rect.from_corner_points(x1=40, y1=60, x2=140, y2=110)
    transform = vitpose_estimator.crop_transform(region=region, mirror=False)

    padded_width = (transform @ [140.0, 85.0, 1.0] - transform @ [40.0, 85.0, 1.0])[0]

    assert padded_width * vitpose_estimator.region_padding == pytest.approx(width)


def test_the_mirrored_crop_shows_the_left_of_the_region_on_its_right(
    vitpose_estimator: TShirtKeypointEstimator,
) -> None:
    """
    The mirrored crop flips the region about the crop's vertical center line.
    """
    _, width = vitpose_estimator.input_size
    region = Rect.from_corner_points(x1=40, y1=60, x2=140, y2=110)
    pixel = np.array([50.0, 70.0, 1.0])

    plain = vitpose_estimator.crop_transform(region=region, mirror=False) @ pixel
    mirrored = vitpose_estimator.crop_transform(region=region, mirror=True) @ pixel

    assert np.allclose(mirrored, [width - 1 - plain[0], plain[1]])


def gaussian_heatmap(*, center: tuple[float, float]) -> npt.NDArray[np.float32]:
    """
    :return: One 32 by 32 heatmap of a Gaussian with a standard deviation of two cells,
        peaking at the (x, y) center, which may lie between cells.
    """
    rows, columns = np.mgrid[0:32, 0:32]
    squared_distance = (columns - center[0]) ** 2 + (rows - center[1]) ** 2
    return np.exp(-squared_distance / (2 * 2.0**2))[np.newaxis].astype(np.float32)


def test_a_heatmaps_peak_is_found_between_cells(
    vitpose_estimator: TShirtKeypointEstimator,
) -> None:
    """
    The peak of a Gaussian centered between cells is found within a tenth of a cell.
    """
    center = (12.4, 17.7)

    peaks, _ = vitpose_estimator.heatmap_peaks(heatmaps=gaussian_heatmap(center=center))

    assert peaks[0] == pytest.approx(center, abs=0.1)


def test_a_heatmaps_peak_value_is_read_from_the_heatmap(
    vitpose_estimator: TShirtKeypointEstimator,
) -> None:
    """
    The confidence of a keypoint is the heatmap's value in the peak cell, not the
    smoothed value.
    """
    heatmap = gaussian_heatmap(center=(12.0, 17.0))

    _, values = vitpose_estimator.heatmap_peaks(heatmaps=heatmap)

    assert values[0] == pytest.approx(heatmap[0, 17, 12])


def test_a_model_for_other_keypoints_is_refused(tmp_path: Path) -> None:
    """
    A model that does not give one heatmap per garment keypoint cannot be loaded.
    """
    configuration = small_untrained_keypoint_model().config
    configuration.num_labels = len(GarmentKeypoint) - 1
    VitPoseForPoseEstimation(configuration).save_pretrained(tmp_path)

    with pytest.raises(KeypointModelMismatch):
        TShirtKeypointEstimator.from_directory(directory=tmp_path)


def test_the_estimate_has_a_pixel_and_a_confidence_for_every_keypoint(
    vitpose_estimator: TShirtKeypointEstimator,
) -> None:
    """
    However sure the model is, the estimate holds each keypoint once.
    """
    image = np.random.default_rng(0).integers(0, 255, (120, 160, 3), dtype=np.uint8)

    estimate = vitpose_estimator.estimate(
        image=image, region=Rect.from_corner_points(x1=40, y1=30, x2=120, y2=90)
    )

    assert estimate.pixels.shape == (len(GarmentKeypoint), 2)
    assert estimate.confidences.shape == (len(GarmentKeypoint),)


# %% combining the views of a T-shirt whose sides the model confuses


class HemCorner(Enum):
    """
    The color image pixel of each hem corner of the T-shirt the model is shown.
    """

    BOTTOM_LEFT = (50.0, 80.0)
    TOP_RIGHT = (110.0, 40.0)


@dataclass(kw_only=True)
class ModelResponse:
    """
    A Gaussian peak in the heatmap the model gives for a keypoint.
    """

    keypoint: GarmentKeypoint
    """
    The keypoint the model takes the pixel for.
    """

    pixel: tuple[float, float]
    """
    The (x, y) of the color image pixel the heatmap peaks at.
    """

    strength: float
    """
    The heatmap's value at the peak.
    """


@dataclass(kw_only=True)
class ChosenResponsesEstimator(TShirtKeypointEstimator):
    """
    A keypoint estimator whose model answers with chosen responses instead of looking at
    the crops.
    """

    region: Rect
    """
    The region the estimator is asked about.
    """

    responses: list[ModelResponse] = field(default_factory=list)
    """
    What the model finds in the crop of the region.
    """

    mirrored_responses: list[ModelResponse] = field(default_factory=list)
    """
    What the model finds in the region's mirror image, given for the keypoints and the
    pixels of the image that is not mirrored.
    """

    def heatmaps(self, *, crops: npt.NDArray[np.float32]) -> npt.NDArray[np.float32]:
        """
        :meth:`TShirtKeypointEstimator.heatmaps`, with one cell per pixel of the crop.
        """
        keypoints = list(GarmentKeypoint)
        _, _, rows, columns = crops.shape
        heatmaps = np.zeros((len(crops), len(keypoints), rows, columns), np.float32)
        cell_rows, cell_columns = np.mgrid[0:rows, 0:columns]
        for view, responses in enumerate((self.responses, self.mirrored_responses)):
            mirror = bool(view)
            transform = self.crop_transform(region=self.region, mirror=mirror)
            for response in responses:
                keypoint = response.keypoint.mirrored if mirror else response.keypoint
                column, row = transform @ [*response.pixel, 1.0]
                squared_distance = (cell_columns - column) ** 2 + (cell_rows - row) ** 2
                heatmap = heatmaps[view, keypoints.index(keypoint)]
                np.maximum(
                    heatmap,
                    response.strength
                    * np.exp(-squared_distance / (2 * self.heatmap_smoothing**2)),
                    out=heatmap,
                )
        return heatmaps

    def estimated_pixel(self, *, keypoint: GarmentKeypoint) -> npt.NDArray[np.float64]:
        """
        :return: The pixel the estimator puts the keypoint at.
        """
        image = np.zeros((120, 160, 3), dtype=np.uint8)
        estimate = self.estimate(image=image, region=self.region)
        return estimate.pixels[list(GarmentKeypoint).index(keypoint)]


def hem_responses(
    *, left: HemCorner, right: HemCorner, strength: float = 0.5
) -> list[ModelResponse]:
    """
    :return: The model naming the given corners the left and the right hem corner, and
        sure of which sleeve is which.
    """
    return [
        ModelResponse(
            keypoint=GarmentKeypoint.WAIST_LEFT, pixel=left.value, strength=strength
        ),
        ModelResponse(
            keypoint=GarmentKeypoint.WAIST_RIGHT, pixel=right.value, strength=strength
        ),
        ModelResponse(
            keypoint=GarmentKeypoint.SLEEVE_LEFT_TOP, pixel=(42.0, 88.0), strength=1.0
        ),
        ModelResponse(
            keypoint=GarmentKeypoint.SLEEVE_LEFT_BOTTOM,
            pixel=(48.0, 88.0),
            strength=1.0,
        ),
        ModelResponse(
            keypoint=GarmentKeypoint.SLEEVE_RIGHT_TOP, pixel=(118.0, 32.0), strength=1.0
        ),
        ModelResponse(
            keypoint=GarmentKeypoint.SLEEVE_RIGHT_BOTTOM,
            pixel=(112.0, 32.0),
            strength=1.0,
        ),
    ]


@pytest.fixture
def chosen_responses_estimator() -> ChosenResponsesEstimator:
    """
    :return: An estimator asked about a region holding both hem corners, whose model has
        no responses yet.
    """
    return ChosenResponsesEstimator(
        model=small_untrained_keypoint_model(),
        region=Rect.from_corner_points(x1=40, y1=30, x2=120, y2=90),
    )


def test_hem_corners_named_the_other_way_round_in_the_mirror_image_stay_apart(
    chosen_responses_estimator: ChosenResponsesEstimator,
) -> None:
    """
    Where the two views find the same hem corners but swap their names, each corner is
    named as in the view surer of them, not placed midway between the two.
    """
    chosen_responses_estimator.responses = hem_responses(
        left=HemCorner.BOTTOM_LEFT, right=HemCorner.TOP_RIGHT, strength=0.6
    )
    chosen_responses_estimator.mirrored_responses = hem_responses(
        left=HemCorner.TOP_RIGHT, right=HemCorner.BOTTOM_LEFT, strength=0.4
    )

    left = chosen_responses_estimator.estimated_pixel(
        keypoint=GarmentKeypoint.WAIST_LEFT
    )
    right = chosen_responses_estimator.estimated_pixel(
        keypoint=GarmentKeypoint.WAIST_RIGHT
    )

    assert left == pytest.approx(HemCorner.BOTTOM_LEFT.value, abs=0.5)
    assert right == pytest.approx(HemCorner.TOP_RIGHT.value, abs=0.5)


def test_a_view_finding_both_hem_corners_wins_over_one_finding_a_single_corner(
    chosen_responses_estimator: ChosenResponsesEstimator,
) -> None:
    """
    Where one view gives both hem corners' names to one corner, both come from the other
    view, even though that one is less sure.
    """
    chosen_responses_estimator.responses = hem_responses(
        left=HemCorner.BOTTOM_LEFT, right=HemCorner.TOP_RIGHT, strength=0.4
    )
    chosen_responses_estimator.mirrored_responses = hem_responses(
        left=HemCorner.TOP_RIGHT, right=HemCorner.TOP_RIGHT, strength=0.6
    )

    left = chosen_responses_estimator.estimated_pixel(
        keypoint=GarmentKeypoint.WAIST_LEFT
    )

    assert left == pytest.approx(HemCorner.BOTTOM_LEFT.value, abs=0.5)


def test_the_second_hem_corner_is_found_by_its_weaker_response(
    chosen_responses_estimator: ChosenResponsesEstimator,
) -> None:
    """
    Where both views give both hem corners' names to one corner, the left one moves to
    the corner the model responds to less strongly.
    """
    single_corner = hem_responses(left=HemCorner.TOP_RIGHT, right=HemCorner.TOP_RIGHT)
    chosen_responses_estimator.responses = [
        *single_corner,
        ModelResponse(
            keypoint=GarmentKeypoint.WAIST_LEFT,
            pixel=HemCorner.BOTTOM_LEFT.value,
            strength=0.2,
        ),
    ]
    chosen_responses_estimator.mirrored_responses = single_corner

    left = chosen_responses_estimator.estimated_pixel(
        keypoint=GarmentKeypoint.WAIST_LEFT
    )

    assert left == pytest.approx(HemCorner.BOTTOM_LEFT.value, abs=0.5)


def test_a_second_hem_corner_the_model_does_not_respond_to_is_not_made_up(
    chosen_responses_estimator: ChosenResponsesEstimator,
) -> None:
    """
    With no response anywhere else, both hem corners stay on the only corner found.
    """
    single_corner = hem_responses(left=HemCorner.TOP_RIGHT, right=HemCorner.TOP_RIGHT)
    chosen_responses_estimator.responses = single_corner
    chosen_responses_estimator.mirrored_responses = single_corner

    left = chosen_responses_estimator.estimated_pixel(
        keypoint=GarmentKeypoint.WAIST_LEFT
    )

    assert left == pytest.approx(HemCorner.TOP_RIGHT.value, abs=0.5)


@pytest.mark.parametrize(
    "mirrored_pixel, expected_pixel",
    [
        pytest.param((82.0, 60.0), (81.0, 60.0), id="views agree: their mean"),
        pytest.param((60.0, 60.0), (80.0, 60.0), id="views disagree: the surer one"),
    ],
)
def test_the_neck_middle_is_averaged_only_where_the_views_agree(
    chosen_responses_estimator: ChosenResponsesEstimator,
    mirrored_pixel: tuple[float, float],
    expected_pixel: tuple[float, float],
) -> None:
    """
    Two views finding the neck middle on the same spot are averaged; of two finding it
    on different spots, the surer one counts.
    """
    chosen_responses_estimator.responses = [
        ModelResponse(
            keypoint=GarmentKeypoint.NECK_MIDDLE, pixel=(80.0, 60.0), strength=0.6
        )
    ]
    chosen_responses_estimator.mirrored_responses = [
        ModelResponse(
            keypoint=GarmentKeypoint.NECK_MIDDLE, pixel=mirrored_pixel, strength=0.4
        )
    ]

    neck_middle = chosen_responses_estimator.estimated_pixel(
        keypoint=GarmentKeypoint.NECK_MIDDLE
    )

    assert neck_middle == pytest.approx(expected_pixel, abs=0.5)


# %% answering the query


def test_the_query_answer_holds_a_named_pose_per_keypoint(
    cas: CAS, t_shirt_hypothesis: ObjectHypothesis, scene: ClothOnTableScene
) -> None:
    """
    Each keypoint is answered as a pose in the world frame, whose source names the
    keypoint, with an attribute giving the estimator's confidence in it.
    """
    annotator = keypoint_annotator(
        estimate=pixels_with(pixel=(120.0, 130.0), confidence=0.8)
    )
    [annotation] = annotate_keypoints(annotator=annotator, cas=cas)
    object_designator = ObjectDesignator()

    TShirtKeypoints2ODConverter().convert(
        annotation=annotation, cas=cas, object_designator=object_designator
    )

    assert object_designator.pose_source == [
        keypoint.value for keypoint in GarmentKeypoint
    ]
    assert {pose.header.frame_id for pose in object_designator.pose} == {
        str(scene.world_frame.name)
    }
    assert object_designator.pose[0].pose.position.x == pytest.approx(
        float(annotation.keypoints[0].position.point.to_np()[0])
    )
    assert object_designator.attribute[0] == (
        f"{GarmentKeypoint.SHOULDER_LEFT.value} confidence 0.800"
    )


def test_the_query_result_converts_keypoint_annotations() -> None:
    """
    The query result knows how to answer with the keypoints of a T-shirt.
    """
    assert isinstance(
        GenerateQueryResult().type_converter[TShirtKeypointAnnotation],
        TShirtKeypoints2ODConverter,
    )


# %% the keypoint names


def test_a_keypoint_mirrored_is_the_same_point_on_the_other_side() -> None:
    """
    The left top of a sleeve mirrored is the right top of the other sleeve, and every
    keypoint mirrored twice is itself.
    """
    assert GarmentKeypoint.SLEEVE_LEFT_TOP.mirrored == GarmentKeypoint.SLEEVE_RIGHT_TOP
    assert all(keypoint.mirrored.mirrored == keypoint for keypoint in GarmentKeypoint)


def test_a_keypoint_on_the_middle_line_is_its_own_mirror_image() -> None:
    """
    The middle of the neck hem lies on no side and stays where it is when mirrored.
    """
    assert GarmentKeypoint.NECK_MIDDLE.side is None
    assert GarmentKeypoint.NECK_MIDDLE.mirrored is GarmentKeypoint.NECK_MIDDLE


def test_a_keypoint_on_a_side_is_the_point_on_that_side() -> None:
    """
    The left shoulder on the right side is the right shoulder, and on the left side
    itself.
    """
    assert (
        GarmentKeypoint.SHOULDER_LEFT.on_side(side=Side.RIGHT)
        is GarmentKeypoint.SHOULDER_RIGHT
    )
    assert (
        GarmentKeypoint.SHOULDER_LEFT.on_side(side=Side.LEFT)
        is GarmentKeypoint.SHOULDER_LEFT
    )


def test_a_keypoint_on_the_middle_line_is_on_either_side() -> None:
    """
    The crotch of trousers lies on their middle line, so it is the same point on either
    side.
    """
    assert {GarmentKeypoint.CROTCH.on_side(side=side) for side in Side} == {
        GarmentKeypoint.CROTCH
    }


def test_a_hem_corner_of_trousers_belongs_to_the_trousers() -> None:
    """
    The outer corner of a trouser leg's hem names the sides of the trousers, not of the
    top.
    """
    assert GarmentKeypoint.HEM_LEFT_OUTER.garment_part is GarmentPart.TROUSERS
    assert GarmentKeypoint.WAIST_LEFT.garment_part is GarmentPart.TOP


# %% the subtree


@pytest.fixture
def subtree(monkeypatch: pytest.MonkeyPatch) -> list:
    """
    :return: The behaviours of the subtree, built without loading any model.
    """
    monkeypatch.setattr(Owlv2Processor, "from_pretrained", MagicMock())
    monkeypatch.setattr(Owlv2ForObjectDetection, "from_pretrained", MagicMock())
    keypoint_model = MagicMock()
    keypoint_model.return_value.to.return_value.eval.return_value.config.num_labels = (
        len(GarmentKeypoint)
    )
    monkeypatch.setattr(VitPoseForPoseEstimation, "from_pretrained", keypoint_model)
    monkeypatch.setattr(
        "robokudo.annotators.open_vocabulary_object_detection_annotator.SegmentAnythingModel",
        MagicMock(),
    )
    sequence = Subtree(keypoint_model_directory=Path("keypoint_model")).implementation()
    return list(sequence.children)


def test_the_subtree_detects_t_shirts_on_a_plane_before_finding_their_keypoints(
    subtree: list,
) -> None:
    """
    The surface plane and the T-shirts are found before the keypoints are placed on the
    plane.
    """
    kinds = [type(behaviour) for behaviour in subtree]
    (detection,) = [
        behaviour
        for behaviour in subtree
        if isinstance(behaviour, OpenVocabularyObjectDetectionAnnotator)
    ]

    assert detection.descriptor.parameters.classes == list(TShirtClassName)
    assert kinds.index(PlaneAnnotator) < kinds.index(TShirtKeypointAnnotator)
    assert kinds.index(OpenVocabularyObjectDetectionAnnotator) < kinds.index(
        TShirtKeypointAnnotator
    )


def test_the_subtree_finds_the_edges_of_segmented_t_shirts(subtree: list) -> None:
    """
    The edges are found once the surface plane and the T-shirts, which are segmented for
    it, are known.
    """
    kinds = [type(behaviour) for behaviour in subtree]
    detection = subtree[kinds.index(OpenVocabularyObjectDetectionAnnotator)]

    assert detection.descriptor.parameters.precision_mode
    assert kinds.index(PlaneAnnotator) < kinds.index(ClothEdgeAnnotator)
    assert kinds.index(OpenVocabularyObjectDetectionAnnotator) < kinds.index(
        ClothEdgeAnnotator
    )


def test_the_subtree_answers_the_query_last(subtree: list) -> None:
    """
    The query is answered once the keypoints are found.
    """
    kinds = [type(behaviour) for behaviour in subtree]

    assert kinds.index(TShirtKeypointAnnotator) < kinds.index(GenerateQueryResult)
    assert kinds[-1] is GenerateQueryResult
