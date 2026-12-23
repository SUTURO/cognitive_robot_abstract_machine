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

from experiments.garment_keypoint_dataset.appearance import (
    ChestPrinting,
    GarmentPrint,
    TextureGenerator,
    TextureStyle,
)
from experiments.garment_keypoint_dataset.dataset_files import (
    CocoAnnotation,
    CocoCategory,
    DatasetCategory,
    UltralyticsPoseConfiguration,
    YoloPoseLabel,
)
from experiments.garment_keypoint_dataset.exceptions import (
    GarmentCategoryWithoutFolds,
)
from experiments.garment_keypoint_dataset.folding import (
    FoldLine,
    FoldSamplerByCategory,
    GarmentFold,
    HoodieFoldSampler,
    OneArmFoldKind,
    OneArmFoldSampler,
    OutlineDistortion,
    ShirtKeypointPositions,
    TrousersFoldSampler,
    VestFoldSampler,
    WrinkleField,
)
from experiments.garment_keypoint_dataset.garment import (
    FoldNetCentreKeypoint,
    FoldNetGarmentFile,
    FoldNetInformationKey,
    FoldNetKeypoint,
    FoldNetTrousersKeypoint,
    GarmentCategory,
    GarmentMesh,
)
from experiments.garment_keypoint_dataset.generator import (
    DatasetDirectory,
    DatasetFile,
    DatasetSplit,
    TShirtKeypointDatasetGenerator,
)
from experiments.garment_keypoint_dataset.labels import (
    KeypointLabel,
    KeypointLabeller,
    KeypointVisibility,
    PixelBox,
)
from experiments.garment_keypoint_dataset.rendering import MujocoSceneRenderer
from experiments.garment_keypoint_dataset.scene import (
    CameraPlacement,
    Distractor,
    DistractorShape,
    HSRHeadCamera,
    SurroundingsSampler,
    TShirtScene,
)
from robokudo.types.tshirt_keypoints import GarmentKeypoint, GarmentPart, Side

from .flat_garment import (
    FlatHoodieGarment,
    FlatTrousersGarment,
    FlatTShirtGarment,
)


# %% the keypoints of a garment part


def keypoints_of(*, garment_part: GarmentPart) -> list[GarmentKeypoint]:
    """
    :return: The keypoints of the garment part, in the order of :class:`GarmentKeypoint`.
    """
    return [
        keypoint
        for keypoint in GarmentKeypoint
        if keypoint.garment_part is garment_part
    ]


def keypoints_on_sides_of(*, garment_part: GarmentPart) -> list[GarmentKeypoint]:
    """
    :return: The keypoints of the garment part that lie on one of its sides; for a top,
        those of the aRTF Clothes dataset.
    """
    return [
        keypoint
        for keypoint in keypoints_of(garment_part=garment_part)
        if keypoint.side is not None
    ]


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


def labels_by_keypoint(*, scene: TShirtScene) -> dict[GarmentKeypoint, KeypointLabel]:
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
    assert [
        keypoint.garment_keypoint for keypoint in FoldNetKeypoint
    ] == keypoints_on_sides_of(garment_part=GarmentPart.TOP)


def test_every_centre_keypoint_has_its_foldnet_name() -> None:
    """
    The FoldNet centre keypoints together stand for every centre keypoint.
    """
    assert {keypoint.garment_keypoint for keypoint in FoldNetCentreKeypoint} == {
        keypoint
        for keypoint in GarmentKeypoint
        if keypoint.garment_part is GarmentPart.TOP and keypoint.side is None
    }


def test_the_front_and_back_middle_of_the_neck_hem_are_the_neck_middle() -> None:
    """
    Which side of the neck hem lies on top does not matter: FoldNet's front and back
    middle of the neck hem are both the neck middle.
    """
    assert {
        FoldNetCentreKeypoint.NECK_FRONT.garment_keypoint,
        FoldNetCentreKeypoint.NECK_BACK.garment_keypoint,
    } == {GarmentKeypoint.NECK_MIDDLE}


def test_a_foldnet_top_carries_its_neck_middle_on_both_middles_of_its_neck_hem(
    flat_tshirt: FlatTShirtGarment, tmp_path: Path
) -> None:
    """
    The neck middle of a loaded FoldNet top lies on the vertices of the front middle of
    its neck hem and on those of the back middle.
    """
    directory = flat_tshirt.write_foldnet_directory(directory=tmp_path)
    information_file = directory / FoldNetGarmentFile.INFORMATION
    information = json.loads(information_file.read_text())
    indices = information[FoldNetInformationKey.TRIANGULATION][
        FoldNetInformationKey.KEYPOINT_INDICES
    ]
    indices[FoldNetCentreKeypoint.NECK_BACK.value] = [0]
    information_file.write_text(json.dumps(information))

    garment = GarmentMesh.from_foldnet_directory(directory=directory)

    assert garment.keypoint_vertices[GarmentKeypoint.NECK_MIDDLE] == [
        *indices[FoldNetCentreKeypoint.NECK_FRONT.value],
        0,
    ]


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

    assert garment.category is flat_tshirt.category
    assert list(garment.keypoint_vertices) == [
        *flat_tshirt.outline,
        *flat_tshirt.inside,
    ]
    for keypoint in garment.keypoint_vertices:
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


# %% the other FoldNet garments


def test_every_trousers_keypoint_has_its_foldnet_name() -> None:
    """
    Each FoldNet trousers keypoint stands for the trousers keypoint it is named as, and
    together they cover all of them.
    """
    assert [
        keypoint.garment_keypoint for keypoint in FoldNetTrousersKeypoint
    ] == keypoints_of(garment_part=GarmentPart.TROUSERS)


def test_foldnet_trousers_carry_only_their_own_keypoints(tmp_path: Path) -> None:
    """
    FoldNet names a trousers' waistband ends as it names a T-shirt's bottom corners;
    trousers are loaded with the trousers keypoints alone, each where its vertex lies.
    """
    flat_trousers = FlatTrousersGarment()

    garment = GarmentMesh.from_foldnet_directory(
        directory=flat_trousers.write_foldnet_directory(directory=tmp_path)
    )

    assert garment.category is GarmentCategory.TROUSERS
    trousers_keypoints = keypoints_of(garment_part=GarmentPart.TROUSERS)
    assert set(garment.keypoint_vertices) == set(trousers_keypoints)
    for keypoint in trousers_keypoints:
        assert np.allclose(
            garment.keypoint_position(keypoint=keypoint),
            flat_trousers.position(keypoint=keypoint),
        )


def test_mirroring_a_trousers_keypoint_swaps_its_leg() -> None:
    """
    A point on one leg mirrors to the same point on the other; a point on the middle
    line mirrors to itself.
    """
    assert GarmentKeypoint.HEM_LEFT_OUTER.mirrored is GarmentKeypoint.HEM_RIGHT_OUTER
    assert GarmentKeypoint.WAISTBAND_RIGHT.mirrored is GarmentKeypoint.WAISTBAND_LEFT
    assert GarmentKeypoint.CROTCH.mirrored is GarmentKeypoint.CROTCH


def test_only_garments_with_a_chest_carry_prints() -> None:
    """
    Every top has a chest to print on; trousers have none.
    """
    assert [category for category in GarmentCategory if category.has_chest] == [
        GarmentCategory.TSHIRT,
        GarmentCategory.HOODIE,
        GarmentCategory.VEST,
    ]


# %% folding


def test_a_fold_mirrors_the_flap_across_its_line_onto_the_cloth(
    garment: GarmentMesh, flat_tshirt: FlatTShirtGarment, left_over_right: GarmentFold
) -> None:
    """
    The left sleeve lands mirrored across the fold line, above the cloth's thickness;
    the right half stays where it was.
    """
    folded = left_over_right.apply(garment=garment)

    left_sleeve = folded.keypoint_position(keypoint=GarmentKeypoint.SLEEVE_LEFT_TOP)
    right_sleeve = folded.keypoint_position(keypoint=GarmentKeypoint.SLEEVE_RIGHT_TOP)
    mirrored = left_over_right.line.mirror(
        points=flat_tshirt.position(keypoint=GarmentKeypoint.SLEEVE_LEFT_TOP)[None, :2]
    )[0]
    assert np.allclose(left_sleeve[:2], mirrored)
    assert left_sleeve[2] > flat_tshirt.thickness
    assert np.array_equal(
        right_sleeve, flat_tshirt.position(keypoint=GarmentKeypoint.SLEEVE_RIGHT_TOP)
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
            GarmentKeypoint.SLEEVE_LEFT_TOP,
            GarmentKeypoint.ARMPIT_RIGHT,
        ),
        (
            OneArmFoldKind.SIDE_IN,
            GarmentKeypoint.ARMPIT_LEFT,
            GarmentKeypoint.ARMPIT_RIGHT,
        ),
        (
            OneArmFoldKind.HALF_SIDEWAYS,
            GarmentKeypoint.WAIST_LEFT,
            GarmentKeypoint.WAIST_RIGHT,
        ),
        (
            OneArmFoldKind.CORNER_IN,
            GarmentKeypoint.WAIST_LEFT,
            GarmentKeypoint.ARMPIT_LEFT,
        ),
        (
            OneArmFoldKind.BOTTOM_UP,
            GarmentKeypoint.WAIST_LEFT,
            GarmentKeypoint.NECK_LEFT,
        ),
    ],
)
def test_each_one_arm_fold_moves_the_part_it_is_named_for(
    garment: GarmentMesh,
    kind: OneArmFoldKind,
    side: Side,
    moved: GarmentKeypoint,
    staying: GarmentKeypoint,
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
        keypoint=GarmentKeypoint.SLEEVE_LEFT_TOP
    )

    flat_sleeve = flat_tshirt.position(keypoint=GarmentKeypoint.SLEEVE_LEFT_TOP)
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


# %% the quickest fold of each garment


def unjittered_fold(
    *,
    sampler: TrousersFoldSampler | VestFoldSampler | HoodieFoldSampler,
    garment: GarmentMesh,
) -> GarmentMesh:
    """
    :return: The garment after the sampler's whole sequence, its lines placed exactly.
    """
    sampler.maximum_line_turn = 0.0
    sampler.maximum_line_shift = 0.0
    return sampler.fold(garment=garment, random=np.random.default_rng(0)).garment


def test_trousers_are_folded_leg_onto_leg_then_hems_onto_the_waistband() -> None:
    """
    The first fold halves the trousers' width along their middle line, the second lays
    the stacked hems on the middle of the folded waistband.
    """
    flat = FlatTrousersGarment().garment()

    folded = unjittered_fold(sampler=TrousersFoldSampler(), garment=flat)

    hems = np.mean(
        [
            folded.keypoint_position(keypoint=keypoint)[:2]
            for keypoint in (
                GarmentKeypoint.HEM_LEFT_OUTER,
                GarmentKeypoint.HEM_LEFT_INNER,
                GarmentKeypoint.HEM_RIGHT_INNER,
                GarmentKeypoint.HEM_RIGHT_OUTER,
            )
        ],
        axis=0,
    )
    folded_waistband = (
        flat.keypoint_position(keypoint=GarmentKeypoint.WAISTBAND_MIDDLE)[:2]
        + flat.keypoint_position(keypoint=GarmentKeypoint.WAISTBAND_RIGHT)[:2]
    ) / 2.0
    assert np.allclose(np.abs(hems), np.abs(folded_waistband), atol=1e-6)
    sides = np.sign(folded.vertices[np.abs(folded.vertices[:, 0]) > 1e-6, 0])
    assert len(set(sides)) == 1


def test_a_vest_is_folded_in_half_then_hem_onto_shoulders() -> None:
    """
    The first fold halves the top's width along its middle line, the second lays the hem
    up at the height of the shoulders.
    """
    flat = FlatTShirtGarment(category=GarmentCategory.VEST).garment()
    shoulder = flat.keypoint_position(keypoint=GarmentKeypoint.SHOULDER_RIGHT)

    folded = unjittered_fold(sampler=VestFoldSampler(), garment=flat)

    assert ShirtKeypointPositions(garment=folded).waist_middle[1] == pytest.approx(
        shoulder[1]
    )
    sides = np.sign(folded.vertices[np.abs(folded.vertices[:, 0]) > 1e-6, 0])
    assert len(set(sides)) == 1


def test_a_hoodie_has_its_sleeves_folded_in_then_its_hood_laid_on_its_hem() -> None:
    """
    Both sleeves end up on the body, between the armpits, and the top of the hood on the
    middle of the hem.
    """
    flat = FlatHoodieGarment().garment()
    keypoints = ShirtKeypointPositions(garment=flat)
    armpit = abs(keypoints.position(keypoint=GarmentKeypoint.ARMPIT_LEFT)[0])

    folded = unjittered_fold(sampler=HoodieFoldSampler(), garment=flat)

    for sleeve in (GarmentKeypoint.SLEEVE_LEFT_TOP, GarmentKeypoint.SLEEVE_RIGHT_TOP):
        assert abs(folded.keypoint_position(keypoint=sleeve)[0]) < armpit
    assert np.allclose(
        folded.keypoint_position(keypoint=GarmentKeypoint.HOOD_TOP)[:2],
        keypoints.waist_middle,
        atol=1e-6,
    )


def test_an_unfinished_sequence_stops_after_each_number_of_folds() -> None:
    """
    A garment shown before its sequence is finished has had any number of the folds,
    from none to all but the last.
    """
    sampler = TrousersFoldSampler(unfinished_probability=1.0)
    flat = FlatTrousersGarment().garment()

    counts = {
        len(sampler.fold(garment=flat, random=np.random.default_rng(seed)).folds)
        for seed in range(30)
    }

    assert counts == set(range(len(sampler.steps)))


def test_each_category_is_folded_by_its_own_sampler() -> None:
    """
    The sampler of the garment's category chooses its folds; a category without one
    cannot be folded.
    """
    trousers = TrousersFoldSampler()
    sampler = FoldSamplerByCategory(samplers={GarmentCategory.TROUSERS: trousers})

    folded = sampler.fold(
        garment=FlatTrousersGarment().garment(), random=np.random.default_rng(0)
    )

    assert [fold.kind for fold in folded.folds] == [
        step.kind for step in trousers.steps
    ]
    with pytest.raises(GarmentCategoryWithoutFolds):
        sampler.fold(
            garment=FlatTShirtGarment().garment(), random=np.random.default_rng(0)
        )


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
    armpit = flat_tshirt.position(keypoint=GarmentKeypoint.ARMPIT_LEFT)
    waist = flat_tshirt.position(keypoint=GarmentKeypoint.WAIST_LEFT)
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
    covered = GarmentKeypoint.SLEEVE_LEFT_TOP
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
        category=GarmentCategory.TSHIRT,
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

    def projected(keypoint: GarmentKeypoint) -> np.ndarray:
        """
        :return: The pixel the camera model projects the keypoint to.
        """
        camera_point = (flat_tshirt.position(keypoint=keypoint) - [0.0, 0.0, 1.0]) * [
            1.0,
            -1.0,
            -1.0,
        ]
        return (intrinsics @ camera_point)[:2] / camera_point[2]

    left_side = projected(GarmentKeypoint.WAIST_LEFT)[0]
    right_side = projected(GarmentKeypoint.WAIST_RIGHT)[0]
    neck_line = projected(GarmentKeypoint.NECK_LEFT)[1]
    waist_line = projected(GarmentKeypoint.WAIST_LEFT)[1]
    sleeve_bottom_line = projected(GarmentKeypoint.SLEEVE_LEFT_BOTTOM)[1]
    neck_columns = slice(
        int(math.ceil(projected(GarmentKeypoint.NECK_LEFT)[0])),
        int(projected(GarmentKeypoint.NECK_RIGHT)[0]),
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

    assert {labels[keypoint].visibility for keypoint in garment.keypoint_vertices} == {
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

    covered = (GarmentKeypoint.ARMPIT_RIGHT, GarmentKeypoint.SLEEVE_RIGHT_TOP)
    assert {labels[keypoint].visibility for keypoint in covered} == {
        KeypointVisibility.HIDDEN
    }
    assert {
        labels[keypoint].visibility
        for keypoint in keypoints_on_sides_of(garment_part=GarmentPart.TOP)
        if keypoint.side is Side.LEFT
    } == {KeypointVisibility.VISIBLE}


def camera_looking_at(*, eye: tuple[float, float, float]) -> np.ndarray:
    """
    :return: The pose of a camera at ``eye`` looking at the middle of the table top, the
        image's x level.
    """
    forward = -np.array(eye) / np.linalg.norm(eye)
    right = np.cross(forward, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    world_T_camera = np.eye(4)
    world_T_camera[:3, :3] = np.column_stack([right, np.cross(forward, right), forward])
    world_T_camera[:3, 3] = eye
    return world_T_camera


def two_layer_neck(*, garment: GarmentMesh) -> tuple[GarmentMesh, int, int]:
    """
    :return: The garment with its neck middle on two vertices, as on a FoldNet top: one
        on the upper layer, 5 cm nearer the hem than one on the table; then the upper
        and the lower vertex.
    """
    [lower] = garment.keypoint_vertices[GarmentKeypoint.NECK_MIDDLE]
    target = garment.vertices[lower] - np.array([0.0, 0.05, 0.0])
    raised = np.flatnonzero(garment.vertices[:, 2] > 0.0)
    upper = int(
        raised[
            np.argmin(np.linalg.norm(garment.vertices[raised, :2] - target[:2], axis=1))
        ]
    )
    return (
        replace(
            garment,
            keypoint_vertices={
                **garment.keypoint_vertices,
                GarmentKeypoint.NECK_MIDDLE: [upper, lower],
            },
        ),
        upper,
        lower,
    )


@pytest.mark.parametrize("turned_over", [False, True], ids=["front up", "back up"])
def test_the_neck_middle_is_labelled_on_the_layer_on_top(
    garment: GarmentMesh, turned_over: bool
) -> None:
    """
    Seen aslant from beyond the neck, where the lower middle of the neck hem lies nearer
    the camera whichever side is up, the neck middle is labelled on the one on top.
    """
    two_layers, upper, lower = two_layer_neck(garment=garment)
    shown = two_layers.turned_over() if turned_over else two_layers
    on_top = lower if turned_over else upper
    scene = scene_of(
        garment=shown,
        world_T_camera=camera_looking_at(eye=(0.0, 1.2, 0.8)),
    )
    camera_T_world = np.linalg.inv(scene.world_T_camera)
    seen = camera_T_world[:3, :3] @ shown.vertices[on_top] + camera_T_world[:3, 3]
    expected = (scene.camera_model.intrinsic_matrix @ seen)[:2] / seen[2]

    label = labels_by_keypoint(scene=scene)[GarmentKeypoint.NECK_MIDDLE]

    assert (label.x, label.y) == pytest.approx(tuple(expected), abs=1e-6)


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

    assert labels[GarmentKeypoint.SLEEVE_LEFT_TOP].visibility is (
        KeypointVisibility.OUTSIDE_IMAGE
    )
    assert labels[GarmentKeypoint.NECK_LEFT].visibility is KeypointVisibility.VISIBLE


def test_keypoints_a_garment_lacks_are_left_unlabelled() -> None:
    """
    Trousers carry none of a top's keypoints, so those are labelled as outside the
    image, while the trousers' own are seen.
    """
    trousers = FlatTrousersGarment().garment()
    scene = scene_of(garment=trousers, world_T_camera=camera_above(height=1.5))

    labels = labels_by_keypoint(scene=scene)

    assert {
        keypoint: labels[keypoint].visibility
        for keypoint in GarmentCategory.labelled_keypoints
    } == {
        keypoint: (
            KeypointVisibility.VISIBLE
            if keypoint in trousers.keypoint_vertices
            else KeypointVisibility.OUTSIDE_IMAGE
        )
        for keypoint in GarmentCategory.labelled_keypoints
    }


# %% the dataset's files


@pytest.fixture
def mixed_labels() -> list[KeypointLabel]:
    """
    :return: Labels with the first keypoint visible, the second hidden and the rest
        outside the image.
    """
    visibilities = [KeypointVisibility.VISIBLE, KeypointVisibility.HIDDEN] + [
        KeypointVisibility.OUTSIDE_IMAGE
    ] * (len(GarmentCategory.labelled_keypoints) - 2)
    return [
        KeypointLabel(keypoint=keypoint, x=64.0, y=48.0, visibility=visibility)
        for keypoint, visibility in zip(
            GarmentCategory.labelled_keypoints, visibilities
        )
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
        YoloPoseLabel(category=DatasetCategory.TSHIRT, box=box, labels=mixed_labels)
        .to_line(image_width=640, image_height=480)
        .split()
    )

    assert [float(value) for value in values[:5]] == [0.0, 0.25, 0.25, 0.5, 0.5]
    assert [float(value) for value in values[5:11]] == [0.1, 0.1, 2.0, 0.0, 0.0, 0.0]
    assert len(values) == 5 + 3 * len(GarmentCategory.labelled_keypoints)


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
        category=DatasetCategory.TSHIRT,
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

    assert [GarmentCategory.labelled_keypoints[index] for index in flip] == [
        keypoint.mirrored for keypoint in GarmentCategory.labelled_keypoints
    ]


def test_a_label_names_the_category_of_its_garment(
    mixed_labels: list[KeypointLabel],
) -> None:
    """
    The YOLO class counts the dataset categories from 0, the COCO category from 1.
    """
    box = PixelBox(left=0.0, top=0.0, width=10.0, height=10.0)

    line = YoloPoseLabel(
        category=DatasetCategory.TROUSERS, box=box, labels=mixed_labels
    ).to_line(image_width=640, image_height=480)
    annotation = CocoAnnotation.from_labels(
        annotation_id=1,
        image_id=1,
        category=DatasetCategory.TROUSERS,
        box=box,
        labels=mixed_labels,
    )

    assert int(line.split()[0]) == DatasetCategory.TROUSERS - 1
    assert annotation.category_id == DatasetCategory.TROUSERS


def test_every_garment_category_is_a_dataset_category() -> None:
    """
    Each kind of FoldNet garment is annotated as the dataset category of its name.
    """
    assert [
        DatasetCategory.from_garment_category(category=category).name
        for category in GarmentCategory
    ] == [category.name for category in GarmentCategory]


def test_a_category_outline_joins_only_its_own_keypoints() -> None:
    """
    The skeleton drawn for trousers runs round the trousers' keypoints, never through a
    top's.
    """
    category = CocoCategory.from_dataset_category(category=DatasetCategory.TROUSERS)

    joined = {
        category.keypoints[index - 1] for pair in category.skeleton for index in pair
    }

    assert joined == set(keypoints_of(garment_part=GarmentPart.TROUSERS))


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
    assert configuration["kpt_shape"] == [len(GarmentCategory.labelled_keypoints), 3]


def test_the_generator_labels_trousers_as_trousers_and_never_prints_on_them(
    tmp_path: Path,
) -> None:
    """
    Trousers are written as the trousers category, folded by the sampler given for them,
    and never carry a chest print however likely prints are.
    """
    flat_trousers = FlatTrousersGarment()
    garment_directories = []
    for index in range(2):
        directory = tmp_path / "foldnet" / str(index)
        directory.mkdir(parents=True)
        garment_directories.append(
            flat_trousers.write_foldnet_directory(directory=directory)
        )
    output = tmp_path / "dataset"

    TShirtKeypointDatasetGenerator(
        garment_directories=garment_directories,
        output_directory=output,
        image_count=2,
        validation_fraction=0.0,
        test_fraction=0.0,
        print_probability=1.0,
        fold_sampler=FoldSamplerByCategory(
            samplers={GarmentCategory.TROUSERS: TrousersFoldSampler()}
        ),
    ).generate()

    records = [
        json.loads(line)
        for line in (output / DatasetFile.GENERATION_RECORDS).read_text().splitlines()
    ]
    classes = {
        int(label.read_text().split()[0])
        for label in (output / DatasetDirectory.LABELS / DatasetSplit.TRAIN).iterdir()
    }
    assert [record["printed"] for record in records] == [False, False]
    assert [[fold["kind"] for fold in record["folds"]] for record in records] == [
        [step.kind for step in TrousersFoldSampler().steps]
    ] * 2
    assert classes == {DatasetCategory.TROUSERS - 1}
