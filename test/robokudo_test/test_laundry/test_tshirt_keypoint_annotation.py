"""
Tests for finding the keypoints of detected T-shirts, placing them on the surface the
shirts lie on, answering a query with them and recording them in the semantic digital
twin.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
import numpy.typing as npt
import open3d
import pytest
from robokudo_msgs.msg import ObjectDesignator
from transformers import (
    Owlv2ForObjectDetection,
    Owlv2Processor,
    VitPoseBackboneConfig,
    VitPoseConfig,
    VitPoseForPoseEstimation,
)

import robokudo.world
from robokudo.annotators.laundry.exceptions import (
    SurfacePlaneMissing,
    TShirtNotAnnotated,
)
from robokudo.annotators.open_vocabulary_object_detection_annotator import (
    OpenVocabularyObjectDetectionAnnotator,
)
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.annotators.query import GenerateQueryResult
from robokudo.annotators.semantic_annotation_connector import (
    SemanticAnnotationConnector,
)
from robokudo.annotators.laundry.tshirt_keypoint_connector import (
    TShirtKeypointConnector,
)
from robokudo.annotators.laundry.tshirt_keypoint_estimator import (
    TShirtKeypointEstimator,
    TShirtKeypointPixels,
)
from robokudo.annotators.laundry.tshirt_keypoints import TShirtKeypointAnnotator
from robokudo.cas import CAS, CASViews
from robokudo.descriptors.analysis_engines.subtree_tshirt_keypoints import Subtree
from robokudo.types.annotation import Classification, Plane
from robokudo.types.cv import Rect
from robokudo.types.scene import ObjectHypothesis
from robokudo.types.tshirt_keypoints import (
    Side,
    TShirtClassName,
    TShirtKeypoint,
    TShirtKeypointAnnotation,
)
from robokudo.utils.annotation_conversion import TShirtKeypoints2ODConverter
from krrood_spatial_math.spatial_types import Point3
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Table,
    TShirt,
    TShirtLandmark,
    TShirtLandmarkPosition,
)
from semantic_digital_twin.world import World

from ..dataset.cloth_on_table import ClothOnTableScene
from ..dataset.table_in_world import SquareTableInWorld
from ..dataset.annotator_pipeline import place_in_pipeline, update_in_pipeline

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
        self.regions.append(region)
        return self.estimate_to_return


def pixels_with(
    *, pixel: tuple[float, float], confidence: float
) -> TShirtKeypointPixels:
    """
    :return: Every keypoint at the same pixel, with the same confidence.
    """
    keypoint_count = len(TShirtKeypoint)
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
    descriptor = TShirtKeypointAnnotator.Descriptor()
    descriptor.parameters.cloth_thickness = cloth_thickness
    return TShirtKeypointAnnotator(
        estimator=FixedKeypointEstimator(
            model=small_untrained_keypoint_model(), estimate_to_return=estimate
        ),
        descriptor=descriptor,
    )


def annotate_keypoints(
    *, annotator: TShirtKeypointAnnotator, cas: CAS
) -> list[TShirtKeypointAnnotation]:
    """
    :return: The keypoint annotations of every hypothesis after the annotator ran.
    """
    place_in_pipeline(annotator, cas)
    annotator.compute()
    return [
        annotation
        for hypothesis in cas.filter_annotations_by_type(ObjectHypothesis)
        for annotation in CAS.filter_by_type(
            TShirtKeypointAnnotation, hypothesis.annotations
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
        TShirtKeypoint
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

    assert TShirtKeypoint.SHOULDER_LEFT not in [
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

    with pytest.raises(SurfacePlaneMissing):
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
def test_a_keypoint_over_the_table_lies_on_it(cas: CAS) -> None:
    """
    The ray through the cloth's middle meets the table's top.
    """
    height = 0.001
    annotator = keypoint_annotator(
        estimate=pixels_with(pixel=(150.0, 150.0), confidence=0.9),
        cloth_thickness=height,
    )

    [annotation] = annotate_keypoints(annotator=annotator, cas=cas)

    depth = 1.0 - height
    assert np.allclose(
        annotation.keypoints[0].position.point.to_np()[:3],
        [depth / 2, -depth / 2, height],
        atol=1e-9,
    )


@pytest.mark.usefixtures("t_shirt_hypothesis", "table_under_the_t_shirt")
def test_a_keypoint_beyond_the_tables_edge_lies_on_the_cloth_hanging_down(
    cas: CAS,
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

    [annotation] = annotate_keypoints(annotator=annotator, cas=cas)

    ray_length = (0.3 - thickness) / 0.2
    assert np.allclose(
        annotation.keypoints[0].position.point.to_np()[:3],
        [0.3 - thickness, -0.3 * ray_length, 1.0 - ray_length],
        atol=1e-9,
    )


@pytest.mark.usefixtures("t_shirt_hypothesis", "table_under_the_t_shirt")
def test_a_keypoint_beyond_a_side_the_camera_cannot_see_is_left_out(
    cas: CAS,
) -> None:
    """
    Right of the table the ray only meets its far side above the table, where no cloth
    hangs.
    """
    annotator = keypoint_annotator(
        estimate=pixels_with(pixel=(190.0, 150.0), confidence=0.9)
    )

    [annotation] = annotate_keypoints(annotator=annotator, cas=cas)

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

    [annotation] = annotate_keypoints(annotator=annotator, cas=cas)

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

    red, green, blue = annotator.keypoint_marker_color.to_rgb()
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
    cas.set_ref(CASViews.CLOUD, cloud)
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
            np.asarray(sphere.vertex_colors), annotator.keypoint_marker_color.to_rgb()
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
    keypoints = list(TShirtKeypoint)
    estimate = TShirtKeypointPixels(
        pixels=np.arange(2 * len(keypoints), dtype=np.float64).reshape(-1, 2),
        confidences=np.arange(len(keypoints), dtype=np.float64),
    )

    mirrored = estimate.mirrored

    assert np.array_equal(
        mirrored.pixels[keypoints.index(TShirtKeypoint.SHOULDER_RIGHT)],
        estimate.pixels[keypoints.index(TShirtKeypoint.SHOULDER_LEFT)],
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
                for keypoint in TShirtKeypoint
            ],
            dtype=np.float64,
        ),
        confidences=np.ones(len(TShirtKeypoint)),
    )


def test_the_side_towards_the_bottom_left_keeps_its_name_left() -> None:
    """
    Keypoints named left that lie towards the image's bottom-left stay named left.
    """
    estimate = sides_apart(left=(-10.0, 10.0))

    assert estimate.left_towards_bottom_left is estimate


def test_the_side_towards_the_top_right_is_renamed_right() -> None:
    """
    Keypoints named left that lie towards the image's top-right are given to the right
    side, as the aRTF Clothes dataset names them.
    """
    estimate = sides_apart(left=(10.0, -10.0))

    renamed = estimate.left_towards_bottom_left

    assert np.array_equal(renamed.pixels, estimate.mirrored.pixels)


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
        num_labels=len(TShirtKeypoint),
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
        region=Rect.from_corner_points(40, 60, 140, 110), mirror=False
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
    region = Rect.from_corner_points(40, 60, 140, 110)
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
    region = Rect.from_corner_points(40, 60, 140, 110)
    pixel = np.array([50.0, 70.0, 1.0])

    plain = vitpose_estimator.crop_transform(region=region, mirror=False) @ pixel
    mirrored = vitpose_estimator.crop_transform(region=region, mirror=True) @ pixel

    assert np.allclose(mirrored, [width - 1 - plain[0], plain[1]])


def test_a_heatmaps_peak_is_found_between_cells() -> None:
    """
    A peak lying between two cells, with a parabola through its neighbours, is found at
    the parabola's top.
    """
    heatmap = np.zeros((1, 5, 5), dtype=np.float32)
    heatmap[0, 2, 1:4] = [0.5, 1.0, 0.75]

    peaks, values = TShirtKeypointEstimator.heatmap_peaks(heatmaps=heatmap)

    assert peaks[0] == pytest.approx([2.0 + 0.5 * 0.25 / 0.75, 2.0])
    assert values[0] == pytest.approx(1.0)


def test_the_estimate_has_a_pixel_and_a_confidence_for_every_keypoint(
    vitpose_estimator: TShirtKeypointEstimator,
) -> None:
    """
    However sure the model is, the estimate holds each keypoint once.
    """
    image = np.random.default_rng(0).integers(0, 255, (120, 160, 3), dtype=np.uint8)

    estimate = vitpose_estimator.estimate(
        image=image, region=Rect.from_corner_points(40, 30, 120, 90)
    )

    assert estimate.pixels.shape == (len(TShirtKeypoint), 2)
    assert estimate.confidences.shape == (len(TShirtKeypoint),)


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

    TShirtKeypoints2ODConverter().convert(annotation, cas, object_designator)

    assert object_designator.pose_source == [
        keypoint.value for keypoint in TShirtKeypoint
    ]
    assert {pose.header.frame_id for pose in object_designator.pose} == {
        str(scene.world_frame.name)
    }
    assert object_designator.pose[0].pose.position.x == pytest.approx(
        float(annotation.keypoints[0].position.point.to_np()[0])
    )
    assert object_designator.attribute[0] == (
        f"{TShirtKeypoint.SHOULDER_LEFT.value} confidence 0.800"
    )


def test_the_query_result_converts_keypoint_annotations() -> None:
    """
    The query result knows how to answer with the keypoints of a T-shirt.
    """
    assert isinstance(
        GenerateQueryResult().type_converter[TShirtKeypointAnnotation],
        TShirtKeypoints2ODConverter,
    )


# %% recording the keypoints on the T-shirt in the world


@pytest.fixture
def annotated_t_shirt_hypothesis(
    cas: CAS, t_shirt_hypothesis: ObjectHypothesis
) -> ObjectHypothesis:
    """
    :return: The T-shirt hypothesis, annotated with its keypoints and believed in
        RoboKudo's world.
    """
    annotator = keypoint_annotator(
        estimate=pixels_with(pixel=(120.0, 130.0), confidence=0.8)
    )
    annotate_keypoints(annotator=annotator, cas=cas)
    robokudo.world.add_object_hypothesis_as_belief_state(t_shirt_hypothesis, cas)
    return t_shirt_hypothesis


def test_the_t_shirt_records_its_keypoints_as_landmarks(
    cas: CAS, annotated_t_shirt_hypothesis: ObjectHypothesis, perception_world: World
) -> None:
    """
    The keypoints found on the T-shirt become landmarks of its body's T-shirt
    annotation, each where the keypoint was placed.
    """
    with perception_world.modify_world():
        t_shirt = TShirt(
            root=robokudo.world.find_believed_body(annotated_t_shirt_hypothesis),
            class_label=TShirtClassName.T_SHIRT,
        )
        perception_world.add_semantic_annotation(t_shirt)
    [annotation] = CAS.filter_by_type(
        TShirtKeypointAnnotation, annotated_t_shirt_hypothesis.annotations
    )

    update_in_pipeline(TShirtKeypointConnector(), cas)

    expected = {
        detected.position.keypoint.landmark: detected.position.point.to_np()
        for detected in annotation.keypoints
    }
    assert {
        landmark_position.landmark for landmark_position in t_shirt.landmark_positions
    } == set(expected)
    for landmark_position in t_shirt.landmark_positions:
        np.testing.assert_allclose(
            landmark_position.position.to_np(), expected[landmark_position.landmark]
        )


def test_the_t_shirt_keeps_the_landmarks_its_keypoints_left_out(
    cas: CAS, annotated_t_shirt_hypothesis: ObjectHypothesis, perception_world: World
) -> None:
    """
    A landmark known before and not among the keypoints found stays where it was known,
    since an arm or a fold may hide it.
    """
    root = perception_world.root
    hidden = TShirtLandmarkPosition(
        landmark=TShirtLandmark.LEFT_HEM,
        position=Point3(0.1, 0.2, 0.3, reference_frame=root),
    )
    with perception_world.modify_world():
        t_shirt = TShirt(
            root=robokudo.world.find_believed_body(annotated_t_shirt_hypothesis),
            class_label=TShirtClassName.T_SHIRT,
        )
        perception_world.add_semantic_annotation(t_shirt)
        t_shirt.update_landmark_positions(landmark_positions=[hidden])
    [annotation] = CAS.filter_by_type(
        TShirtKeypointAnnotation, annotated_t_shirt_hypothesis.annotations
    )
    annotation.keypoints = [
        detected
        for detected in annotation.keypoints
        if detected.position.keypoint.landmark is not TShirtLandmark.LEFT_HEM
    ]

    update_in_pipeline(TShirtKeypointConnector(), cas)

    assert t_shirt.landmark_position(landmark=TShirtLandmark.LEFT_HEM) == hidden


@pytest.mark.usefixtures("annotator_output_buffer", "annotated_t_shirt_hypothesis")
def test_keypoints_on_a_body_not_annotated_as_t_shirt_are_refused(cas: CAS) -> None:
    """
    The keypoints have nowhere to be recorded when the body is no T-shirt.
    """
    with pytest.raises(TShirtNotAnnotated):
        update_in_pipeline(TShirtKeypointConnector(), cas)


# %% the keypoint names


def test_every_landmark_is_the_landmark_of_exactly_one_keypoint() -> None:
    """
    The aRTF keypoints and the landmarks of the semantic digital twin name the same
    twelve points.
    """
    assert sorted(keypoint.landmark for keypoint in TShirtKeypoint) == sorted(
        TShirtLandmark
    )


def test_a_waist_keypoint_is_the_hem_corner_on_its_side() -> None:
    """
    ARTF calls the hem corners the waist.
    """
    assert TShirtKeypoint.WAIST_LEFT.landmark is TShirtLandmark.LEFT_HEM
    assert TShirtKeypoint.WAIST_RIGHT.landmark is TShirtLandmark.RIGHT_HEM


def test_a_keypoint_mirrored_is_the_same_point_on_the_other_side() -> None:
    """
    Mirroring swaps left and right and leaves the rest of the point's identity alone.
    """
    assert TShirtKeypoint.SLEEVE_LEFT_TOP.mirrored == TShirtKeypoint.SLEEVE_RIGHT_TOP
    assert all(keypoint.mirrored.mirrored == keypoint for keypoint in TShirtKeypoint)


# %% the subtree


@pytest.fixture
def subtree(monkeypatch: pytest.MonkeyPatch) -> list:
    """
    :return: The behaviours of the subtree, built without loading any model.
    """
    monkeypatch.setattr(Owlv2Processor, "from_pretrained", MagicMock())
    monkeypatch.setattr(Owlv2ForObjectDetection, "from_pretrained", MagicMock())
    monkeypatch.setattr(VitPoseForPoseEstimation, "from_pretrained", MagicMock())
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


def test_the_subtree_records_t_shirts_before_their_keypoints_and_then_answers(
    subtree: list,
) -> None:
    """
    A detected T-shirt is annotated as a :class:`TShirt` before its keypoints are
    recorded on it, and the query is answered last.
    """
    kinds = [type(behaviour) for behaviour in subtree]
    (annotation_connector,) = [
        behaviour
        for behaviour in subtree
        if isinstance(behaviour, SemanticAnnotationConnector)
    ]

    assert annotation_connector.descriptor.parameters.semantic_annotation_types == {
        TShirtClassName.T_SHIRT: TShirt
    }
    assert kinds.index(SemanticAnnotationConnector) < kinds.index(
        TShirtKeypointConnector
    )
    assert kinds[-1] is GenerateQueryResult
