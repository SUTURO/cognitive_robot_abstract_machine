"""
Tests for the ways to fold a T-shirt, worked out from where its landmarks lie.
"""

from __future__ import annotations

import numpy
import pytest

from coraplex.robot_plans.actions.composite.folding import (
    AcrossLine,
    FoldingStyle,
    FoldMove,
    GarmentPoint,
    SleevesInBottomUp,
    SleevesInSideOver,
    TwoFold,
)
from krrood_spatial_math.spatial_types import Point3Dimensional
from semantic_digital_twin.semantic_annotations.exceptions import (
    LandmarkPositionUnknown,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    TShirt,
    TShirtLandmark,
    TShirtLandmarkPosition,
)
from semantic_digital_twin.world import World

# %% a T-shirt lying spread out


@pytest.fixture
def t_shirt() -> TShirt:
    """
    :return: A T-shirt in a world of its own, none of its landmarks known.
    """
    world = World.create_with_root_body(root_body_name="root")
    with world.modify_world():
        return TShirt.create_with_new_body_in_world(name="t_shirt", world=world)


@pytest.fixture
def spread_out_t_shirt(t_shirt: TShirt) -> TShirt:
    """
    :return: The T-shirt lying spread out with all its landmarks known, its hem middle
        at the origin, its neck along the x-axis and its right side towards negative y.
    """
    root = t_shirt._world.root
    right_side = {
        TShirtLandmark.RIGHT_HEM: (0.0, -0.25),
        TShirtLandmark.RIGHT_ARMPIT: (0.45, -0.25),
        TShirtLandmark.RIGHT_SLEEVE_BOTTOM: (0.5, -0.45),
        TShirtLandmark.RIGHT_SLEEVE_TOP: (0.65, -0.4),
        TShirtLandmark.RIGHT_SHOULDER: (0.65, -0.25),
        TShirtLandmark.RIGHT_COLLAR: (0.68, -0.08),
    }
    mirrored = {
        TShirtLandmark(landmark.value.replace("right", "left")): (x, -y)
        for landmark, (x, y) in right_side.items()
    }
    with t_shirt._world.modify_world():
        t_shirt.update_landmark_positions(
            landmark_positions=[
                TShirtLandmarkPosition(
                    landmark=landmark,
                    position=Point3Dimensional(x, y, 0.0, reference_frame=root),
                )
                for landmark, (x, y) in {**right_side, **mirrored}.items()
            ]
        )
    return t_shirt


def landmark_point(t_shirt: TShirt, landmark: TShirtLandmark) -> numpy.ndarray:
    """
    :param t_shirt: A T-shirt whose landmark is known.
    :param landmark: The landmark.
    :return: Where the landmark lies, as x, y and z.
    """
    return t_shirt.landmark_position(landmark=landmark).position.to_np()[:3]


# %% points of a T-shirt


def test_the_neck_middle_lies_between_the_collar_points(
    spread_out_t_shirt: TShirt,
) -> None:
    """
    A point given by several landmarks lies midway between them.
    """
    expected = (
        landmark_point(spread_out_t_shirt, TShirtLandmark.LEFT_COLLAR)
        + landmark_point(spread_out_t_shirt, TShirtLandmark.RIGHT_COLLAR)
    ) / 2.0

    position = GarmentPoint.neck_middle.world_position(t_shirt=spread_out_t_shirt)

    assert numpy.allclose(position.to_np()[:3], expected)


# %% the lab's two-fold


def test_the_two_fold_lays_the_neck_middle_onto_the_hem_middle(
    spread_out_t_shirt: TShirt,
) -> None:
    """
    The two-fold first lays the top down, the neck middle grasped and laid on the hem
    middle.
    """
    [top_down] = TwoFold().stages[0].moves

    assert top_down.grasped == GarmentPoint.neck_middle
    assert numpy.allclose(
        top_down.target(t_shirt=spread_out_t_shirt).to_np()[:3],
        GarmentPoint.hem_middle.world_position(t_shirt=spread_out_t_shirt).to_np()[:3],
    )


@pytest.mark.parametrize(
    "stage_index, collar, shoulder",
    [
        (1, TShirtLandmark.LEFT_COLLAR, TShirtLandmark.LEFT_SHOULDER),
        (2, TShirtLandmark.RIGHT_COLLAR, TShirtLandmark.RIGHT_SHOULDER),
    ],
)
def test_the_two_fold_lays_a_collar_point_onto_the_neck_middle_and_the_shoulder_onto_the_centre_line(
    spread_out_t_shirt: TShirt,
    stage_index: int,
    collar: TShirtLandmark,
    shoulder: TShirtLandmark,
) -> None:
    """
    Each side of the laid-down top is folded in by laying its collar point on the neck
    middle and its shoulder on the line midway between the hem corners, where it is
    nearest.
    """
    collar_move, shoulder_move = TwoFold().stages[stage_index].moves
    x, _, z = landmark_point(spread_out_t_shirt, shoulder)

    assert collar_move.grasped == GarmentPoint.from_landmark(landmark=collar)
    assert numpy.allclose(
        collar_move.target(t_shirt=spread_out_t_shirt).to_np()[:3],
        GarmentPoint.neck_middle.world_position(t_shirt=spread_out_t_shirt).to_np()[:3],
    )
    assert shoulder_move.grasped == GarmentPoint.from_landmark(landmark=shoulder)
    assert numpy.allclose(
        shoulder_move.target(t_shirt=spread_out_t_shirt).to_np()[:3], [x, 0.0, z]
    )


# %% FoldNet's foldings


def test_folding_over_a_line_lays_a_point_on_its_mirror_image(
    spread_out_t_shirt: TShirt,
) -> None:
    """
    Folding over the line from the right shoulder to the right hem corner, which runs
    along y = -0.25, takes the right sleeve top from y = -0.4 to y = -0.1.
    """
    move = FoldMove(
        grasped=GarmentPoint.from_landmark(landmark=TShirtLandmark.RIGHT_SLEEVE_TOP),
        placement=AcrossLine(
            start=GarmentPoint.from_landmark(landmark=TShirtLandmark.RIGHT_SHOULDER),
            end=GarmentPoint.from_landmark(landmark=TShirtLandmark.RIGHT_HEM),
        ),
    )

    assert numpy.allclose(
        move.target(t_shirt=spread_out_t_shirt).to_np()[:3], [0.65, -0.1, 0.0]
    )


def test_folding_the_bottom_up_lays_the_hem_corners_onto_the_shoulders(
    spread_out_t_shirt: TShirt,
) -> None:
    """
    The last stage of :class:`SleevesInBottomUp` folds the shirt in half across its
    length, laying each hem corner where the shoulder above it lies.
    """
    right_hem, left_hem = SleevesInBottomUp().stages[-1].moves

    assert numpy.allclose(
        right_hem.target(t_shirt=spread_out_t_shirt).to_np()[:3],
        landmark_point(spread_out_t_shirt, TShirtLandmark.RIGHT_SHOULDER),
    )
    assert numpy.allclose(
        left_hem.target(t_shirt=spread_out_t_shirt).to_np()[:3],
        landmark_point(spread_out_t_shirt, TShirtLandmark.LEFT_SHOULDER),
    )


def test_folding_the_left_side_over_lays_it_onto_the_right_side(
    spread_out_t_shirt: TShirt,
) -> None:
    """
    The last stage of :class:`SleevesInSideOver` folds over the centre line, laying the
    left hem corner where the right one lies.
    """
    _, left_hem = SleevesInSideOver().stages[-1].moves

    assert left_hem.grasped == GarmentPoint.from_landmark(
        landmark=TShirtLandmark.LEFT_HEM
    )
    assert numpy.allclose(
        left_hem.target(t_shirt=spread_out_t_shirt).to_np()[:3],
        landmark_point(spread_out_t_shirt, TShirtLandmark.RIGHT_HEM),
    )


# %% every folding


@pytest.mark.parametrize(
    "folding_style",
    [TwoFold(), SleevesInBottomUp(), SleevesInSideOver()],
    ids=lambda folding_style: type(folding_style).__name__,
)
def test_every_fold_stage_needs_at_most_two_grippers(
    folding_style: FoldingStyle,
) -> None:
    """
    A stage is made by both grippers at once at most, as in FoldNet.
    """
    assert all(len(stage.moves) <= 2 for stage in folding_style.stages)


def test_a_fold_move_at_an_unknown_landmark_is_refused(t_shirt: TShirt) -> None:
    """
    Where a move lays a point cannot be worked out before its landmarks were seen.
    """
    [top_down] = TwoFold().stages[0].moves

    with pytest.raises(LandmarkPositionUnknown):
        top_down.target(t_shirt=t_shirt)
