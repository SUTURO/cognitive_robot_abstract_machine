"""
Tests for generating the synthetic T-shirt keypoint dataset: loading FoldNet T-shirts,
turning, distorting and folding them, printing on them, placing them among other things,
rendering them from the HSR's head camera, labelling their keypoints and writing the
dataset's files.
"""

from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

from robokudo.datasets.tshirt_keypoints.appearance import (
    ChestPrinting,
    GarmentPrint,
    TextureGenerator,
    TextureStyle,
)
from robokudo.datasets.tshirt_keypoints.dataset_files import (
    CocoAnnotation,
    UltralyticsPoseConfiguration,
    YoloPoseLabel,
)
from robokudo.datasets.tshirt_keypoints.folding import (
    FoldLine,
    GarmentFold,
    OneArmFoldKind,
    OneArmFoldSampler,
    OutlineDistortion,
    ShirtKeypointPositions,
    WrinkleField,
)
from robokudo.datasets.tshirt_keypoints.garment import FoldNetKeypoint, GarmentMesh
from robokudo.datasets.tshirt_keypoints.generator import (
    DatasetDirectory,
    DatasetFile,
    DatasetSplit,
    TShirtKeypointDatasetGenerator,
)
from robokudo.datasets.tshirt_keypoints.labels import (
    KeypointLabel,
    KeypointLabeller,
    KeypointVisibility,
    PixelBox,
)
from robokudo.datasets.tshirt_keypoints.rendering import MujocoSceneRenderer
from robokudo.datasets.tshirt_keypoints.scene import (
    CameraPlacement,
    Distractor,
    DistractorShape,
    HSRHeadCamera,
    SurroundingsSampler,
    TShirtScene,
)
from semantic_digital_twin.world_description.cloth import Side, TShirtKeypoint

from ..dataset.flat_tshirt_garment import FlatTShirtGarment

# %% fixtures


@pytest.fixture
def flat_tshirt() -> FlatTShirtGarment:
    """
    :return: A small T-shirt lying flat, shaped like a FoldNet T-shirt.
    """
    return FlatTShirtGarment()


@pytest.fixture
def garment(flat_tshirt: FlatTShirtGarment) -> GarmentMesh:
    """
    :return: The T-shirt's mesh.
    """
    return flat_tshirt.garment()


@pytest.fixture
def left_over_right() -> GarmentFold:
    """
    :return: A fold laying the shirt's left half onto its right half along a line 2 cm
        right of its middle, so that the left half reaches past the right half's edges.
    """
    return GarmentFold(
        kind=OneArmFoldKind.HALF_SIDEWAYS,
        side=Side.LEFT,
        line=FoldLine(point=np.array([0.02, 0.0]), direction=np.array([0.0, 1.0])),
    )


def scene_of(*, garment: GarmentMesh, world_T_camera: np.ndarray) -> TShirtScene:
    """
    :return: The garment on a plain table under one light, seen by the HSR's head camera
        from the given pose.
    """
    random = np.random.default_rng(0)
    textures = TextureGenerator()
    return TShirtScene(
        garment=garment,
        garment_texture=textures.texture(style=TextureStyle.CHECKS, random=random),
        table_texture=textures.texture(style=TextureStyle.SOLID, random=random),
        lights=[],
        camera_model=HSRHeadCamera().camera_model,
        world_T_camera=world_T_camera,
    )


def camera_above(
    *, height: float, target: tuple[float, float] = (0.0, 0.0)
) -> np.ndarray:
    """
    :return: The pose of a camera looking straight down at the (x, y) target from the
        given height, the image's x along the world's x.
    """
    world_T_camera = np.eye(4)
    world_T_camera[:3, :3] = np.diag([1.0, -1.0, -1.0])
    world_T_camera[:3, 3] = [*target, height]
    return world_T_camera


def table_points_seen_from_above(
    *, pixels: tuple[np.ndarray, np.ndarray], scene: TShirtScene, height: float
) -> np.ndarray:
    """
    :return: The (x, y) points on the cloth at the given height that the (rows, columns)
        pixels of a camera looking straight down show, one per row.
    """
    intrinsics = scene.camera_model.intrinsic_matrix
    rows, columns = pixels
    distance = scene.world_T_camera[2, 3] - height
    return (
        np.column_stack(
            [
                (columns + 0.5 - intrinsics[0, 2]) * distance / intrinsics[0, 0],
                -(rows + 0.5 - intrinsics[1, 2]) * distance / intrinsics[1, 1],
            ]
        )
        + scene.world_T_camera[:2, 3]
    )


def labels_by_keypoint(*, scene: TShirtScene) -> dict[TShirtKeypoint, KeypointLabel]:
    """
    :return: The label of each keypoint of the rendered scene.
    """
    frame = MujocoSceneRenderer().render(scene=scene)
    return {
        label.keypoint: label
        for label in KeypointLabeller().labels(scene=scene, frame=frame)
    }


# %% the FoldNet T-shirts


def test_every_artf_keypoint_has_its_foldnet_name() -> None:
    """
    Each FoldNet keypoint stands for the aRTF keypoint it is named as, and together they
    cover all of them.
    """
    assert [keypoint.tshirt_keypoint for keypoint in FoldNetKeypoint] == list(
        TShirtKeypoint
    )


def test_a_foldnet_tshirt_carries_its_keypoints_on_their_vertices(
    flat_tshirt: FlatTShirtGarment, tmp_path: Path
) -> None:
    """
    Loading a FoldNet directory keeps the vertex order, so each keypoint lies where its
    vertex indices say.
    """
    garment = GarmentMesh.from_foldnet_directory(
        directory=flat_tshirt.write_foldnet_directory(directory=tmp_path)
    )

    for keypoint in TShirtKeypoint:
        assert np.allclose(
            garment.keypoint_position(keypoint=keypoint),
            flat_tshirt.position(keypoint=keypoint),
        )


def test_a_flattened_garment_is_as_thick_as_asked(garment: GarmentMesh) -> None:
    """
    Flattening squashes the garment to the given height, leaving it on the table.
    """
    flattened = garment.flattened(thickness=0.001)

    assert flattened.vertices[:, 2].max() == pytest.approx(0.001)
    assert flattened.vertices[:, 2].min() == 0.0


# %% folding


def test_a_fold_mirrors_the_flap_across_its_line_onto_the_cloth(
    garment: GarmentMesh, flat_tshirt: FlatTShirtGarment, left_over_right: GarmentFold
) -> None:
    """
    The left sleeve lands mirrored across the fold line, above the cloth's thickness;
    the right half stays where it was.
    """
    folded = left_over_right.apply(garment=garment)

    left_sleeve = folded.keypoint_position(keypoint=TShirtKeypoint.SLEEVE_LEFT_TOP)
    right_sleeve = folded.keypoint_position(keypoint=TShirtKeypoint.SLEEVE_RIGHT_TOP)
    mirrored = left_over_right.line.mirror(
        points=flat_tshirt.position(keypoint=TShirtKeypoint.SLEEVE_LEFT_TOP)[None, :2]
    )[0]
    assert np.allclose(left_sleeve[:2], mirrored)
    assert left_sleeve[2] > flat_tshirt.thickness
    assert np.array_equal(
        right_sleeve, flat_tshirt.position(keypoint=TShirtKeypoint.SLEEVE_RIGHT_TOP)
    )


def test_a_fold_beside_the_garment_leaves_it_as_it_is(garment: GarmentMesh) -> None:
    """
    A fold line with no cloth on its folded side changes nothing.
    """
    fold = GarmentFold(
        kind=OneArmFoldKind.SIDE_IN,
        side=Side.LEFT,
        line=FoldLine(point=np.array([-1.0, 0.0]), direction=np.array([0.0, 1.0])),
    )

    assert fold.apply(garment=garment) is garment


@pytest.mark.parametrize("side", list(Side))
@pytest.mark.parametrize(
    ("kind", "moved", "staying"),
    [
        (
            OneArmFoldKind.SLEEVE_IN,
            TShirtKeypoint.SLEEVE_LEFT_TOP,
            TShirtKeypoint.ARMPIT_RIGHT,
        ),
        (
            OneArmFoldKind.SIDE_IN,
            TShirtKeypoint.ARMPIT_LEFT,
            TShirtKeypoint.ARMPIT_RIGHT,
        ),
        (
            OneArmFoldKind.HALF_SIDEWAYS,
            TShirtKeypoint.WAIST_LEFT,
            TShirtKeypoint.WAIST_RIGHT,
        ),
        (
            OneArmFoldKind.CORNER_IN,
            TShirtKeypoint.WAIST_LEFT,
            TShirtKeypoint.ARMPIT_LEFT,
        ),
        (OneArmFoldKind.BOTTOM_UP, TShirtKeypoint.WAIST_LEFT, TShirtKeypoint.NECK_LEFT),
    ],
)
def test_each_one_arm_fold_moves_the_part_it_is_named_for(
    garment: GarmentMesh,
    kind: OneArmFoldKind,
    side: Side,
    moved: TShirtKeypoint,
    staying: TShirtKeypoint,
) -> None:
    """
    A fold's line puts the part the fold moves on its folded side, on the side the fold
    takes, and keeps another part of the shirt in place.
    """
    line = OneArmFoldSampler().fold_line(
        kind=kind,
        side=side,
        keypoints=ShirtKeypointPositions(garment=garment),
        random=np.random.default_rng(0),
    )
    side_of = (
        (lambda keypoint: keypoint)
        if kind is OneArmFoldKind.BOTTOM_UP
        else (lambda keypoint: keypoint.on_side(side=side))
    )
    if kind is not OneArmFoldKind.BOTTOM_UP and staying.side is not moved.side:
        side_of_staying = staying.on_side(side=side.opposite)
    else:
        side_of_staying = side_of(staying)
    distances = line.signed_distances(
        points=np.array(
            [
                garment.keypoint_position(keypoint=side_of(moved))[:2],
                garment.keypoint_position(keypoint=side_of_staying)[:2],
            ]
        )
    )

    assert distances[0] > 0.0
    assert distances[1] < 0.0


# %% loose and drifting folds


def test_a_fold_turned_a_quarter_stands_its_flap_up_over_its_line(
    garment: GarmentMesh, flat_tshirt: FlatTShirtGarment, left_over_right: GarmentFold
) -> None:
    """
    Turning the flap only a quarter puts the left sleeve straight above the fold line,
    as high above it as it lay away from it.
    """
    standing = replace(left_over_right, turn_angle=math.pi / 2.0)

    sleeve = standing.apply(garment=garment).keypoint_position(
        keypoint=TShirtKeypoint.SLEEVE_LEFT_TOP
    )

    flat_sleeve = flat_tshirt.position(keypoint=TShirtKeypoint.SLEEVE_LEFT_TOP)
    distance = left_over_right.line.signed_distances(points=flat_sleeve[None, :2])[0]
    assert sleeve[0] == pytest.approx(left_over_right.line.point[0])
    assert sleeve[1] == pytest.approx(flat_sleeve[1])
    assert sleeve[2] >= distance


def test_a_drifting_fold_shifts_its_far_edge_by_the_drift_and_keeps_its_crease(
    garment: GarmentMesh, left_over_right: GarmentFold
) -> None:
    """
    The flap's cloth farthest from the line moves by the whole drift, and each point of
    the flap by the share of it its distance from the line gives.
    """
    drift = np.array([0.0, 0.03])
    drifting = replace(left_over_right, flap_drift=drift)

    shifts = (
        drifting.apply(garment=garment).vertices[:, :2]
        - left_over_right.apply(garment=garment).vertices[:, :2]
    )

    distances = left_over_right.line.signed_distances(points=garment.vertices[:, :2])
    flap = distances > 0.0
    assert shifts[flap] == pytest.approx(
        np.outer(distances[flap] / distances[flap].max(), drift)
    )
    assert np.array_equal(shifts[~flap], np.zeros_like(shifts[~flap]))


def test_a_sampler_without_loose_folds_lays_every_flap_flat_where_it_turns(
    garment: GarmentMesh,
) -> None:
    """
    By default every sampled fold turns its flap all the way over, without drift.
    """
    random = np.random.default_rng(1)
    sampler = OneArmFoldSampler()

    folds = [
        fold
        for _ in range(10)
        for fold in sampler.fold(garment=garment, random=random).folds
    ]

    assert folds
    assert all(fold.turn_angle == math.pi for fold in folds)
    assert all(np.array_equal(fold.flap_drift, np.zeros(2)) for fold in folds)


def test_a_sampler_of_loose_folds_leaves_only_the_last_flap_leaning(
    garment: GarmentMesh,
) -> None:
    """
    A sampler that always folds loosely turns the last flap of a sequence between its
    least angle and a half turn, lays every earlier flap flat, and drifts each flap by
    no more than it allows.
    """
    random = np.random.default_rng(2)
    sampler = OneArmFoldSampler(loose_fold_probability=1.0, maximum_flap_drift=0.04)

    sequences = [sampler.fold(garment=garment, random=random).folds for _ in range(20)]

    sequences = [folds for folds in sequences if folds]
    last_turn_angles = np.array([folds[-1].turn_angle for folds in sequences])
    earlier_turn_angles = [
        fold.turn_angle for folds in sequences for fold in folds[:-1]
    ]
    drifts = np.array(
        [np.linalg.norm(fold.flap_drift) for folds in sequences for fold in folds]
    )
    assert last_turn_angles.min() >= sampler.minimum_turn_angle
    assert last_turn_angles.max() < math.pi
    assert earlier_turn_angles
    assert all(turn_angle == math.pi for turn_angle in earlier_turn_angles)
    assert drifts.max() <= sampler.maximum_flap_drift
    assert drifts.min() > 0.0


# %% turning over and pulling out of shape


def test_a_turned_over_garment_lies_mirrored_with_its_lower_layer_on_top(
    garment: GarmentMesh,
) -> None:
    """
    Turning over about the x-axis mirrors the garment across it, and puts the cloth that
    lay highest lowest, still on the table.
    """
    turned = garment.turned_over()

    heights = garment.vertices[:, 2]
    assert turned.vertices[:, 0] == pytest.approx(garment.vertices[:, 0])
    assert turned.vertices[:, 1] == pytest.approx(-garment.vertices[:, 1])
    assert turned.vertices[:, 2] == pytest.approx(heights.max() - heights)


def test_an_outline_distortion_shifts_cloth_by_at_most_its_largest_shift(
    garment: GarmentMesh,
) -> None:
    """
    Every vertex moves across the table by no more than the shift asked for, and keeps
    its height.
    """
    maximum_shift = 0.03
    distortion = OutlineDistortion.random(
        random=np.random.default_rng(4), maximum_shift=maximum_shift
    )

    distorted = distortion.distort(garment=garment).vertices

    shifts = np.linalg.norm(distorted[:, :2] - garment.vertices[:, :2], axis=1)
    assert shifts.max() <= maximum_shift
    assert shifts.max() > 0.0
    assert distorted[:, 2] == pytest.approx(garment.vertices[:, 2])


# %% prints


def test_a_chest_print_lies_upright_and_unmirrored_on_the_chest(
    garment: GarmentMesh, flat_tshirt: FlatTShirtGarment
) -> None:
    """
    A print half as wide as the armpits lie apart, its middle halfway down from the
    armpits, shows as that square seen from above: its top half towards the neck and its
    left half on the left.
    """
    size = 64
    color = np.zeros((size, size, 3), dtype=np.uint8)
    color[: size // 2] = [255, 0, 0]
    color[size // 2 :, : size // 2] = [0, 0, 255]
    color[size // 2 :, size // 2 :] = [0, 255, 0]
    printing = ChestPrinting(
        width_fraction_range=(0.5, 0.5), depth_fraction_range=(0.5, 0.5)
    )
    white = np.full((8, 8, 3), 255, dtype=np.uint8)
    texture = printing.printed_texture(
        texture=white,
        garment=garment,
        garment_print=GarmentPrint(color=color, ink=np.ones((size, size), dtype=bool)),
        random=np.random.default_rng(0),
    )
    scene = replace(
        scene_of(garment=garment, world_T_camera=camera_above(height=1.0)),
        garment_texture=texture,
        table_texture=white // 2,
    )

    frame = MujocoSceneRenderer().render(scene=scene)
    image = frame.color.astype(int)

    def seen(*, channel: int) -> np.ndarray:
        """
        :return: The points on the cloth whose pixels show mostly the given color
            channel.
        """
        others = np.delete(image, channel, axis=2).max(axis=2)
        return table_points_seen_from_above(
            pixels=np.nonzero(
                (image[:, :, channel] > others + 30) & frame.garment_mask
            ),
            scene=scene,
            height=flat_tshirt.thickness,
        )

    top, bottom_left, bottom_right = (seen(channel=channel) for channel in (0, 2, 1))
    armpit = flat_tshirt.position(keypoint=TShirtKeypoint.ARMPIT_LEFT)
    waist = flat_tshirt.position(keypoint=TShirtKeypoint.WAIST_LEFT)
    side = 0.5 * 2.0 * abs(armpit[0])
    middle_height = (armpit[1] + waist[1]) / 2.0
    printed = np.vstack([top, bottom_left, bottom_right])
    assert printed[:, 0].min() == pytest.approx(-side / 2.0, abs=0.005)
    assert printed[:, 0].max() == pytest.approx(side / 2.0, abs=0.005)
    assert top[:, 1].min() == pytest.approx(middle_height, abs=0.005)
    assert top[:, 1].max() == pytest.approx(middle_height + side / 2.0, abs=0.005)
    assert bottom_left[:, 1].min() == pytest.approx(
        middle_height - side / 2.0, abs=0.005
    )
    assert bottom_left[:, 0].max() == pytest.approx(0.0, abs=0.005)
    assert bottom_right[:, 0].min() == pytest.approx(0.0, abs=0.005)


def test_the_garments_own_texture_shows_upright(
    flat_tshirt: FlatTShirtGarment, tmp_path: Path
) -> None:
    """
    The top of a FoldNet texture image, where texture coordinate v is 1, shows at the
    neck, where the stand-in's v is 1.
    """
    texture_file = tmp_path / "texture.png"
    image = np.zeros((16, 16, 3), dtype=np.uint8)
    image[:8] = [0, 0, 255]
    image[8:] = [255, 0, 0]
    cv2.imwrite(str(texture_file), image)
    garment = replace(flat_tshirt.garment(), texture_file=texture_file)
    generator = TShirtKeypointDatasetGenerator(
        garment_directories=[], output_directory=tmp_path
    )
    scene = replace(
        scene_of(garment=garment, world_T_camera=camera_above(height=1.0)),
        garment_texture=generator.garment_texture(
            garment=garment,
            style=TextureStyle.GARMENT_TEXTURE,
            random=np.random.default_rng(0),
        ),
    )

    frame = MujocoSceneRenderer().render(scene=scene)

    garment_rows = np.nonzero(frame.garment_mask.any(axis=1))[0]
    near_neck = frame.color[garment_rows.min() + 5][
        frame.garment_mask[garment_rows.min() + 5]
    ].mean(axis=0)
    assert near_neck[0] > 3 * near_neck[2]


# %% the table and the things around the shirt


def test_the_table_holds_the_garment_clear_of_its_edges(garment: GarmentMesh) -> None:
    """
    However small a table is drawn, the garment lies on it at least the margin from its
    edges.
    """
    surroundings = SurroundingsSampler(table_size_range=(0.1, 1.0))
    random = np.random.default_rng(5)

    tables = [surroundings.table(garment=garment, random=random) for _ in range(50)]

    assert all(
        table.contains(
            points=garment.vertices[:, :2], margin=surroundings.garment_margin - 1e-9
        ).all()
        for table in tables
    )


def test_things_on_the_table_keep_clear_of_the_garment(garment: GarmentMesh) -> None:
    """
    No thing on the table stands within the margin of the box around the garment, and
    every thing on the floor stands off the table.
    """
    surroundings = SurroundingsSampler(maximum_distractors=20)
    random = np.random.default_rng(6)
    table = surroundings.table(garment=garment, random=random)

    distractors = [
        distractor
        for _ in range(20)
        for distractor in surroundings.distractors(
            garment=garment, table=table, random=random
        )
    ]

    on_table = np.array([d.position[2] > 0.0 for d in distractors])
    positions = np.array([d.position[:2] for d in distractors])
    low = garment.vertices[:, :2].min(axis=0) - surroundings.garment_margin
    high = garment.vertices[:, :2].max(axis=0) + surroundings.garment_margin
    inside_garment_box = ((positions > low) & (positions < high)).all(axis=1)
    assert on_table.any() and (~on_table).any()
    assert not inside_garment_box[on_table].any()
    assert not table.contains(points=positions[~on_table]).any()


def test_a_thing_above_a_keypoint_hides_it(garment: GarmentMesh) -> None:
    """
    A box standing over a keypoint hides it from a camera above, and only it.
    """
    covered = TShirtKeypoint.SLEEVE_LEFT_TOP
    box = Distractor(
        shape=DistractorShape.BOX,
        position=np.array([*garment.keypoint_position(keypoint=covered)[:2], 0.05]),
        world_R_distractor=np.eye(3),
        size=np.array([0.02, 0.02, 0.02]),
        color=np.array([1.0, 0.0, 0.0]),
    )
    scene = replace(
        scene_of(garment=garment, world_T_camera=camera_above(height=1.0)),
        distractors=[box],
    )

    labels = labels_by_keypoint(scene=scene)

    assert {
        keypoint
        for keypoint, label in labels.items()
        if label.visibility is KeypointVisibility.HIDDEN
    } == {covered}


# %% wrinkles


def test_wrinkles_raise_every_layer_at_a_point_alike(garment: GarmentMesh) -> None:
    """
    The cloth is raised by at most the field's maximum height, and two layers at the
    same spot are raised by as much, so that they keep their order.
    """
    maximum_height = 0.008
    field = WrinkleField.random(
        random=np.random.default_rng(1), maximum_height=maximum_height
    )
    stacked = GarmentMesh(
        vertices=np.array([[0.05, 0.02, 0.0], [0.05, 0.02, 0.004]]),
        faces=np.zeros((0, 3), dtype=np.int64),
        texture_coordinates=np.zeros((2, 2)),
        keypoint_vertices={},
    )

    wrinkled = field.wrinkle(garment=stacked).vertices
    raised = field.wrinkle(garment=garment).vertices[:, 2] - garment.vertices[:, 2]

    assert wrinkled[1, 2] - wrinkled[0, 2] == pytest.approx(0.004)
    assert raised.min() >= 0.0
    assert raised.max() <= maximum_height


# %% rendering and labelling


def test_the_rendered_garment_lies_where_the_camera_model_projects_it(
    garment: GarmentMesh, flat_tshirt: FlatTShirtGarment
) -> None:
    """
    MuJoCo renders with the HSR camera's focal lengths and off-centre principal point:

    the straight edges of the shirt's body show where the camera model projects them.
    """
    scene = scene_of(garment=garment, world_T_camera=camera_above(height=1.0))
    intrinsics = scene.camera_model.intrinsic_matrix

    def projected(keypoint: TShirtKeypoint) -> np.ndarray:
        """
        :return: The pixel the camera model projects the keypoint to.
        """
        camera_point = (flat_tshirt.position(keypoint=keypoint) - [0.0, 0.0, 1.0]) * [
            1.0,
            -1.0,
            -1.0,
        ]
        return (intrinsics @ camera_point)[:2] / camera_point[2]

    left_side = projected(TShirtKeypoint.WAIST_LEFT)[0]
    right_side = projected(TShirtKeypoint.WAIST_RIGHT)[0]
    neck_line = projected(TShirtKeypoint.NECK_LEFT)[1]
    waist_line = projected(TShirtKeypoint.WAIST_LEFT)[1]
    sleeve_bottom_line = projected(TShirtKeypoint.SLEEVE_LEFT_BOTTOM)[1]
    neck_columns = slice(
        int(math.ceil(projected(TShirtKeypoint.NECK_LEFT)[0])),
        int(projected(TShirtKeypoint.NECK_RIGHT)[0]),
    )

    mask = MujocoSceneRenderer().render(scene=scene).garment_mask

    body_rows = mask[int(math.ceil(sleeve_bottom_line)) + 2 : int(waist_line) - 2]
    body_columns = np.nonzero(body_rows.any(axis=0))[0]
    neck_rows = np.nonzero(mask[:, neck_columns].any(axis=1))[0]
    assert body_columns.min() == pytest.approx(left_side, abs=1.0)
    assert body_columns.max() == pytest.approx(right_side, abs=1.0)
    assert neck_rows.min() == pytest.approx(neck_line, abs=1.0)
    assert neck_rows.max() == pytest.approx(waist_line, abs=1.0)


def test_every_keypoint_of_a_flat_shirt_seen_from_aslant_is_visible(
    garment: GarmentMesh,
) -> None:
    """
    The cloth at a keypoint on the shirt's edge does not hide the keypoint, even from a
    slanted view.
    """
    placement = CameraPlacement(
        distance_range=(1.0, 1.0),
        elevation_range=(math.radians(45.0), math.radians(45.0)),
        target_offset=0.0,
    )
    scene = scene_of(
        garment=garment,
        world_T_camera=placement.world_T_camera(
            garment=garment, random=np.random.default_rng(2)
        ),
    )

    labels = labels_by_keypoint(scene=scene)

    assert {label.visibility for label in labels.values()} == {
        KeypointVisibility.VISIBLE
    }


def test_keypoints_under_a_folded_half_are_hidden_and_those_on_it_visible(
    garment: GarmentMesh, left_over_right: GarmentFold
) -> None:
    """
    After the left half is laid onto the right, the camera sees the left keypoints on
    top, and not the right ones the left half covers.
    """
    scene = scene_of(
        garment=left_over_right.apply(garment=garment),
        world_T_camera=camera_above(height=1.0),
    )

    labels = labels_by_keypoint(scene=scene)

    covered = (TShirtKeypoint.ARMPIT_RIGHT, TShirtKeypoint.SLEEVE_RIGHT_TOP)
    assert {labels[keypoint].visibility for keypoint in covered} == {
        KeypointVisibility.HIDDEN
    }
    assert {
        label.visibility
        for keypoint, label in labels.items()
        if keypoint.side is Side.LEFT
    } == {KeypointVisibility.VISIBLE}


def test_keypoints_beyond_the_image_are_labelled_outside_it(
    garment: GarmentMesh,
) -> None:
    """
    Seen from close above the neck, the sleeves reach beyond the image while the neck is
    in it.
    """
    scene = scene_of(
        garment=garment,
        world_T_camera=camera_above(height=0.3, target=(-0.07, 0.3)),
    )

    labels = labels_by_keypoint(scene=scene)

    assert labels[TShirtKeypoint.SLEEVE_LEFT_TOP].visibility is (
        KeypointVisibility.OUTSIDE_IMAGE
    )
    assert labels[TShirtKeypoint.NECK_LEFT].visibility is KeypointVisibility.VISIBLE


# %% the dataset's files


@pytest.fixture
def mixed_labels() -> list[KeypointLabel]:
    """
    :return: Labels with the first keypoint visible, the second hidden and the rest
        outside the image.
    """
    visibilities = [KeypointVisibility.VISIBLE, KeypointVisibility.HIDDEN] + [
        KeypointVisibility.OUTSIDE_IMAGE
    ] * (len(TShirtKeypoint) - 2)
    return [
        KeypointLabel(keypoint=keypoint, x=64.0, y=48.0, visibility=visibility)
        for keypoint, visibility in zip(TShirtKeypoint, visibilities)
    ]


def test_a_yolo_label_has_the_box_and_only_the_visible_keypoints(
    mixed_labels: list[KeypointLabel],
) -> None:
    """
    Coordinates are fractions of the image's size; keypoints the camera does not see are
    left unlabelled.
    """
    box = PixelBox(left=0.0, top=0.0, width=320.0, height=240.0)

    values = (
        YoloPoseLabel(box=box, labels=mixed_labels)
        .to_line(image_width=640, image_height=480)
        .split()
    )

    assert [float(value) for value in values[:5]] == [0.0, 0.25, 0.25, 0.5, 0.5]
    assert [float(value) for value in values[5:11]] == [0.1, 0.1, 2.0, 0.0, 0.0, 0.0]
    assert len(values) == 5 + 3 * len(TShirtKeypoint)


def test_a_coco_annotation_keeps_hidden_keypoints_flagged_as_hidden(
    mixed_labels: list[KeypointLabel],
) -> None:
    """
    The COCO annotations keep where hidden keypoints lie, flagged as hidden, and count
    only visible ones.
    """
    annotation = CocoAnnotation.from_labels(
        annotation_id=1,
        image_id=1,
        box=PixelBox(left=0.0, top=0.0, width=10.0, height=10.0),
        labels=mixed_labels,
    )

    assert annotation.keypoints[:9] == [
        64.0,
        48.0,
        KeypointVisibility.VISIBLE,
        64.0,
        48.0,
        KeypointVisibility.HIDDEN,
        0.0,
        0.0,
        KeypointVisibility.OUTSIDE_IMAGE,
    ]
    assert annotation.num_keypoints == 1


def test_flipping_an_image_swaps_each_keypoint_with_its_mirror() -> None:
    """
    Training flips images horizontally, which turns each keypoint into the same point on
    the shirt's other side.
    """
    flip = UltralyticsPoseConfiguration(path="", train="", val="", test="").flip_idx

    assert [list(TShirtKeypoint)[index] for index in flip] == [
        keypoint.mirrored for keypoint in TShirtKeypoint
    ]


# %% generating the dataset


def test_the_generator_writes_each_split_from_its_own_tshirts(
    flat_tshirt: FlatTShirtGarment, tmp_path: Path
) -> None:
    """
    Every split gets its share of images, each with its YOLO label and COCO annotation,
    and no T-shirt appears in two splits.
    """
    garment_directories = []
    for index in range(3):
        directory = tmp_path / "foldnet" / str(index)
        directory.mkdir(parents=True)
        garment_directories.append(
            flat_tshirt.write_foldnet_directory(directory=directory)
        )
    output = tmp_path / "dataset"
    generator = TShirtKeypointDatasetGenerator(
        garment_directories=garment_directories,
        output_directory=output,
        image_count=6,
        validation_fraction=1 / 3,
        test_fraction=1 / 3,
    )

    counts = generator.generate()

    records = [
        json.loads(line)
        for line in (output / DatasetFile.GENERATION_RECORDS).read_text().splitlines()
    ]
    garments_by_split = {
        split: {record["garment"] for record in records if record["split"] == split}
        for split in DatasetSplit
    }
    assert counts.counts == {split: 2 for split in DatasetSplit}
    assert all(len(garments) == 1 for garments in garments_by_split.values())
    assert len(set.union(*garments_by_split.values())) == 3
    for split in DatasetSplit:
        images = sorted((output / DatasetDirectory.IMAGES / split).iterdir())
        labels = sorted((output / DatasetDirectory.LABELS / split).iterdir())
        coco = json.loads(
            (output / DatasetFile.ANNOTATIONS_DIRECTORY / f"{split}.json").read_text()
        )
        assert [image.stem for image in images] == [label.stem for label in labels]
        assert len(coco["annotations"]) == len(images) == counts.counts[split]
    configuration = yaml.safe_load(
        (output / DatasetFile.ULTRALYTICS_CONFIGURATION).read_text()
    )
    assert configuration["kpt_shape"] == [len(TShirtKeypoint), 3]
