"""
Tests for detecting the dominant plane of a point cloud.

Open3D's plane segmentation is RANSAC, whose random samples decide which of several
nearly equally good planes wins; on a cloud with off-plane points, two runs can disagree
by enough to move points between the plane and the clusters found above it. The
annotator therefore takes a seed, so a pipeline that needs the same plane every time can
have it.
"""

from __future__ import annotations

# %% Imports
import numpy as np
import open3d
import pytest

# robokudo.pipeline must be imported before robokudo.annotators.outputs: importing
# outputs first trips a circular import between it and robokudo.annotators.core.
import robokudo.pipeline  # noqa: F401
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from py_trees.blackboard import Blackboard
from py_trees.common import Status
from robokudo.annotators.outputs import AnnotatorOutputPerPipelineMap, AnnotatorOutputs
from robokudo.annotators.plane import PlaneAnnotator
from robokudo.cas import CAS, CASViews
from robokudo.pipeline import Pipeline
from robokudo.types.annotation import Plane, PlaneOutline
from semantic_digital_twin.world import World

from .dataset.table_in_world import SquareTableInWorld

SEED = 7
"""
The seed the seeded annotators are given.
"""


def cas_with_a_noisy_plane() -> CAS:
    """
    :return: A CAS whose cloud is a plane at ``z = 1`` with noise, under a scatter of
        points above it, so that RANSAC has several nearly equally good planes to choose
        from; built afresh each time, since an annotator writes its plane into it.
    """
    random_state = np.random.default_rng(0)
    on_the_plane = np.column_stack(
        [
            random_state.uniform(-1.0, 1.0, 3000),
            random_state.uniform(-1.0, 1.0, 3000),
            1.0 + random_state.normal(0.0, 0.01, 3000),
        ]
    )
    above_the_plane = np.column_stack(
        [
            random_state.uniform(-1.0, 1.0, 600),
            random_state.uniform(-1.0, 1.0, 600),
            random_state.uniform(0.5, 1.0, 600),
        ]
    )
    cloud = open3d.geometry.PointCloud()
    cloud.points = open3d.utility.Vector3dVector(
        np.vstack([on_the_plane, above_the_plane])
    )
    cas = CAS()
    cas.set_ref(view_name=CASViews.CLOUD, value=cloud)
    cas.set(
        view_name=CASViews.COLOR_IMAGE, value=np.zeros((200, 200, 3), dtype=np.uint8)
    )
    cas.set(view_name=CASViews.DEPTH_IMAGE, value=np.zeros((200, 200), dtype=np.uint16))
    return cas


def _plane_annotator_in_pipeline(random_seed: int | None) -> PlaneAnnotator:
    """
    :param random_seed: The seed to give the annotator, if any.
    :return: A plane annotator over a fresh noisy cloud, wired up with just enough
        pipeline state to run.
    """
    descriptor = PlaneAnnotator.descriptor_type()
    descriptor.parameters.visualize_plane_model = False
    descriptor.parameters.random_seed = random_seed
    pipeline = Pipeline("TestPipeline")
    pipeline.cas = cas_with_a_noisy_plane()
    annotator = PlaneAnnotator(descriptor=descriptor)
    pipeline.add_child(child=annotator)
    output_map = AnnotatorOutputPerPipelineMap()
    output_map.map[pipeline.name] = AnnotatorOutputs()
    Blackboard().set("annotator_output_pipeline_map_buffer", output_map)
    return annotator


def _detected_plane(annotator: PlaneAnnotator) -> Plane:
    """
    :param annotator: A plane annotator to run once.
    :return: The plane it annotated.
    """
    assert annotator.compute() == Status.SUCCESS
    [plane] = [
        annotation
        for annotation in annotator.get_cas().annotations
        if isinstance(annotation, Plane)
    ]
    return plane


def test_a_seeded_annotator_finds_the_same_plane_every_time() -> None:
    first = _detected_plane(_plane_annotator_in_pipeline(SEED))
    second = _detected_plane(_plane_annotator_in_pipeline(SEED))

    assert np.array_equal(first.model, second.model)
    assert first.inliers == second.inliers


def test_the_seed_is_off_by_default() -> None:
    """
    Default plane detection leaves the random generator seed unspecified.
    """
    assert PlaneAnnotator.descriptor_type().parameters.random_seed is None


# %% heights above a plane


def test_points_on_the_side_of_the_origin_lie_above_the_plane() -> None:
    """
    Heights are measured from the plane, positive towards its frame's origin.
    """
    floor = Plane(model=[0.0, 0.0, 1.0, -1.0])

    heights = floor.heights(
        points=np.array([[0.0, 0.0, 0.7], [0.3, -0.2, 1.0], [0.0, 0.0, 1.2]])
    )

    assert np.allclose(heights, [0.3, 0.0, -0.2])


def test_heights_do_not_depend_on_the_scale_of_the_plane_equation() -> None:
    """
    Every multiple of a plane's equation describes the same plane.
    """
    floor = Plane(model=[0.0, 0.0, -2.0, 2.0])

    heights = floor.heights(points=np.array([[0.0, 0.0, 0.7]]))

    assert np.allclose(heights, [0.3])


# %% where a ray meets a height above a plane


def test_a_ray_towards_the_plane_reaches_a_height_above_it() -> None:
    """
    The point lies on the ray, at the requested height above the plane.
    """
    floor = Plane(model=[0.0, 0.0, 1.0, -1.0])
    direction = np.array([0.5, 0.0, 1.0])

    point = floor.point_on_ray(direction=direction, height=0.25)

    assert np.allclose(point, direction * 0.75)
    assert np.allclose(floor.heights(points=point[np.newaxis]), [0.25])


def test_a_ray_away_from_the_plane_never_comes_down_to_it() -> None:
    """
    A ray pointing away from the plane only rises above it.
    """
    floor = Plane(model=[0.0, 0.0, 1.0, -1.0])

    assert floor.point_on_ray(direction=np.array([0.0, 0.0, -1.0]), height=0.25) is None


def test_a_ray_meeting_the_plane_beyond_its_outline_misses_it(
    table_top: PlaneOutline,
) -> None:
    """
    Past the table's edge there is no surface for the ray to come down to.
    """
    table = Plane(model=[0.0, 0.0, 1.0, -1.0], outline=table_top)

    assert table.point_on_ray(direction=np.array([1.0, 0.0, 1.0]), height=0.0) is None


def test_a_ray_meeting_the_plane_within_its_outline_reaches_it(
    table_top: PlaneOutline,
) -> None:
    """
    The outline only takes away the surface beyond it.
    """
    table = Plane(model=[0.0, 0.0, 1.0, -1.0], outline=table_top)
    direction = np.array([0.1, 0.0, 1.0])

    assert np.allclose(table.point_on_ray(direction=direction, height=0.0), direction)


# %% where a ray meets the sides below a plane's outline


@pytest.fixture
def table_beside_the_camera() -> Plane:
    """
    :return: A table top one metre along the z-axis, from 1.0 m to 0.2 m along the
        negative x-axis and 0.4 m to either side, so the camera sees its side facing
        the positive x-axis.
    """
    return Plane(
        model=[0.0, 0.0, 1.0, -1.0],
        outline=PlaneOutline(
            corners=np.array(
                [
                    [-1.0, -0.4, 1.0],
                    [-0.2, -0.4, 1.0],
                    [-0.2, 0.4, 1.0],
                    [-1.0, 0.4, 1.0],
                ]
            )
        ),
    )


def test_a_ray_past_the_edge_meets_the_side_hanging_down_from_it(
    table_beside_the_camera: Plane,
) -> None:
    """
    The side stands at right angles to the plane, the given distance out from the edge.
    """
    point = table_beside_the_camera.point_on_sides(
        direction=np.array([-0.1, 0.0, 1.0]), distance=0.01
    )

    assert np.allclose(point, [-0.19, 0.0, 1.9])


def test_a_ray_passing_beside_the_edges_end_misses_the_side(
    table_beside_the_camera: Plane,
) -> None:
    """
    A ray that passes below the table beyond the end of an edge meets no side.
    """
    assert (
        table_beside_the_camera.point_on_sides(
            direction=np.array([-0.1, 0.5, 1.0]), distance=0.01
        )
        is None
    )


def test_a_side_facing_away_from_the_camera_is_not_seen(
    table_top: PlaneOutline,
) -> None:
    """
    Past the table's edge right of the camera, the ray only meets the side above the
    plane, which is where no cloth hangs.
    """
    table = Plane(model=[0.0, 0.0, 1.0, -1.0], outline=table_top)

    assert (
        table.point_on_sides(direction=np.array([0.7, 0.0, 1.0]), distance=0.0) is None
    )


def test_a_plane_without_outline_has_no_sides() -> None:
    """
    An unbounded plane has no edges for cloth to hang from.
    """
    floor = Plane(model=[0.0, 0.0, 1.0, -1.0])

    assert (
        floor.point_on_sides(direction=np.array([0.1, 0.0, 1.0]), distance=0.0) is None
    )


# %% the outline of a plane


@pytest.fixture
def table_top() -> PlaneOutline:
    """
    :return: A table top 1.2 m wide and 0.8 m deep, one metre along the z-axis.
    """
    return PlaneOutline(
        corners=np.array(
            [
                [-0.6, -0.4, 1.0],
                [0.6, -0.4, 1.0],
                [0.6, 0.4, 1.0],
                [-0.6, 0.4, 1.0],
            ]
        )
    )


def test_points_above_and_below_the_outline_are_enclosed_by_it(
    table_top: PlaneOutline,
) -> None:
    """
    A point is enclosed wherever along the plane's normal it lies.
    """
    points = np.array([[0.0, 0.0, 1.0], [0.5, 0.3, 0.2], [-0.5, -0.3, 1.5]])

    assert table_top.encloses(points=points).tolist() == [True, True, True]


def test_points_beside_the_outline_are_not_enclosed_by_it(
    table_top: PlaneOutline,
) -> None:
    """
    Points past any edge of the outline lie outside it.
    """
    points = np.array([[0.7, 0.0, 1.0], [0.0, -0.5, 1.0], [-0.7, 0.5, 1.0]])

    assert table_top.encloses(points=points).tolist() == [False, False, False]


def test_a_table_tops_outline_is_seen_from_the_camera(perception_world: World) -> None:
    """
    A camera one metre above the world's origin, looking down, sees the table top one
    metre ahead, with the world's y-axis turned around.
    """
    table = SquareTableInWorld(center_x=0.5, center_y=-0.5, edge_length=0.4).spawn(
        world=perception_world
    )
    world_T_camera = HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
        z=1.0, roll=np.pi, reference_frame=perception_world.root
    )

    outline = PlaneOutline.from_table_top(table=table, world_T_camera=world_T_camera)

    assert np.allclose(
        sorted(outline.corners.tolist()),
        [[0.3, 0.3, 1.0], [0.3, 0.7, 1.0], [0.7, 0.3, 1.0], [0.7, 0.7, 1.0]],
    )
