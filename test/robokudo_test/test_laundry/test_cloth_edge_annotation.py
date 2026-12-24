"""
Tests for finding the straight edges of a T-shirt lying on a table and choosing the one
to grasp.
"""

from __future__ import annotations

import numpy as np
import numpy.typing as npt
import pytest
from krrood_spatial_math.spatial_types import Point3Dimensional, Vector3Dimensional
from robokudo.annotators.laundry.cloth_edge_finder import ClothEdgeFinder
from robokudo.annotators.laundry.cloth_edges import ClothEdgeAnnotator
from robokudo.annotators.laundry.exceptions import ClothMaskMissing
from robokudo.annotators.query import GenerateQueryResult
from robokudo.cas import CAS, CASViews
from robokudo.exceptions import PlaneModelMissing
from robokudo.types.annotation import Classification, Plane
from robokudo.types.camera import RegisteredDepthImage
from robokudo.types.cloth_edges import ClothEdge, ClothEdgeAnnotation
from robokudo.types.cv import ColorToDepthRatio, Point2D, Rect
from robokudo.types.scene import ObjectHypothesis
from robokudo.types.tshirt_keypoints import TShirtClassName
from robokudo.utils.annotation_conversion import ClothEdges2ODConverter
from robokudo_msgs.msg import ObjectDesignator
from scipy.spatial.transform import Rotation
from semantic_digital_twin.world import World

from ..dataset.annotator_pipeline import place_in_pipeline, update_in_pipeline
from ..dataset.folded_cloth_on_table import FoldedClothScene

pytestmark = pytest.mark.usefixtures("annotator_output_buffer")

# %% fixtures and directions


def to_the_left() -> Vector3Dimensional:
    """
    :return: The world's direction towards the left of the image.
    """
    return Vector3Dimensional(-1.0, 0.0, 0.0)


def to_the_right() -> Vector3Dimensional:
    """
    :return: The world's direction towards the right of the image.
    """
    return Vector3Dimensional(1.0, 0.0, 0.0)


@pytest.fixture
def scene(perception_world: World) -> FoldedClothScene:
    """
    :return: A folded cloth seen from one metre above, posed in RoboKudo's world.
    """
    return FoldedClothScene(world_frame=perception_world.root)


def table_plane() -> Plane:
    """
    :return: The table's surface in the camera's optical frame, one metre ahead of it.
    """
    return Plane(model=[0.0, 0.0, 1.0, -1.0])


def cas_with_t_shirt(
    *, scene: FoldedClothScene, classname: str = TShirtClassName.T_SHIRT
) -> CAS:
    """
    :return: A CAS holding the scene, the table's plane and the segmented cloth.
    """
    cas = scene.cas()
    cas.annotations.append(table_plane())
    hypothesis = ObjectHypothesis()
    hypothesis.roi.roi = Rect.from_corner_points(
        x1=0, y1=0, x2=scene.image_size, y2=scene.image_size
    )
    hypothesis.roi.mask = scene.cloth_mask()
    hypothesis.annotations.append(Classification(classname=classname, confidence=0.9))
    cas.annotations.append(hypothesis)
    return cas


def annotated_edges(*, cas: CAS) -> list[ClothEdgeAnnotation]:
    """
    :return: The edge annotations of every hypothesis after the annotator ran.
    """
    update_in_pipeline(ClothEdgeAnnotator(), cas)
    return [
        annotation
        for hypothesis in cas.filter_annotations_by_type(
            type_to_include=ObjectHypothesis
        )
        for annotation in CAS.filter_by_type(
            type_to_include=ClothEdgeAnnotation, input_list=hypothesis.annotations
        )
    ]


# %% finding the edges in an image


def test_a_rectangular_cloth_has_an_edge_on_each_side(scene: FoldedClothScene) -> None:
    """
    The four sides of the cloth are found, each facing away from it.
    """
    [annotation] = annotated_edges(cas=cas_with_t_shirt(scene=scene))

    facing = {
        tuple(int(value) for value in edge.outward.to_np()[:3].round())
        for edge in annotation.edges
    }
    assert len(annotation.edges) == 4
    assert facing == {(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0)}


def test_the_outermost_edge_lies_where_the_cloth_ends(scene: FoldedClothScene) -> None:
    """
    The edge facing left lies at the left side of the cloth, and it is grasped level
    with the cloth's middle, right below the camera, to within two pixels.
    """
    [annotation] = annotated_edges(cas=cas_with_t_shirt(scene=scene))

    edge = annotation.outermost_edge(direction=to_the_left())

    left_column = scene.cloth_region.get_corner_points()[0]
    assert edge.grasp_point.to_np()[:3] == pytest.approx(
        [scene.cloth_side(column=left_column), 0.0, 0.0], abs=2 / scene.focal_length
    )


def test_an_edge_is_as_thick_as_the_cloth_is_high(scene: FoldedClothScene) -> None:
    """
    The thickness of an edge is how high the cloth stands above the table inside it.
    """
    [annotation] = annotated_edges(cas=cas_with_t_shirt(scene=scene))

    assert [edge.thickness for edge in annotation.edges] == pytest.approx(
        [scene.cloth_height / 1000] * 4
    )


def test_an_edge_behind_the_arm_is_not_offered(perception_world: World) -> None:
    """
    Where the arm hides the left of the cloth, the cloth may reach farther than it is
    seen, so no edge is offered there, while the right edge stays available.
    """
    scene = FoldedClothScene(
        world_frame=perception_world.root,
        arm_region=Rect.from_corner_points(x1=140, y1=0, x2=185, y2=400),
    )
    [annotation] = annotated_edges(cas=cas_with_t_shirt(scene=scene))

    assert annotation.outermost_edge(direction=to_the_left()) is None
    assert annotation.outermost_edge(direction=to_the_right()) is not None


def test_only_t_shirts_get_edges(scene: FoldedClothScene) -> None:
    """
    Hypotheses not classified as T-shirts are left alone.
    """
    assert annotated_edges(cas=cas_with_t_shirt(scene=scene, classname="cup")) == []


def test_edges_need_a_detected_surface(scene: FoldedClothScene) -> None:
    """
    Without a plane there is no surface to place the edges on.
    """
    with pytest.raises(PlaneModelMissing):
        update_in_pipeline(ClothEdgeAnnotator(), scene.cas())


def test_edges_need_a_segmented_t_shirt(scene: FoldedClothScene) -> None:
    """
    A T-shirt that was detected but not segmented has no outline to trace.
    """
    cas = cas_with_t_shirt(scene=scene)
    [hypothesis] = cas.filter_annotations_by_type(type_to_include=ObjectHypothesis)
    hypothesis.roi.mask = None

    with pytest.raises(ClothMaskMissing):
        update_in_pipeline(ClothEdgeAnnotator(), cas)


def test_the_edges_are_drawn_into_the_color_image(scene: FoldedClothScene) -> None:
    """
    The grasp point of the left edge is marked in the color of visible edges.
    """
    cas = cas_with_t_shirt(scene=scene)
    annotator = ClothEdgeAnnotator()
    place_in_pipeline(annotator, cas)
    annotator.update()
    [hypothesis] = cas.filter_annotations_by_type(type_to_include=ObjectHypothesis)
    [annotation] = CAS.filter_by_type(
        type_to_include=ClothEdgeAnnotation, input_list=hypothesis.annotations
    )
    edge = annotation.outermost_edge(direction=to_the_left())

    column, row = annotator.color_pixel(
        point=edge.grasp_point, depth=RegisteredDepthImage.from_cas(cas=cas)
    )

    red, green, blue = annotator.visible_edge_color.to_red_green_blue()
    image = annotator.get_annotator_output_struct().image
    assert image[row, column].tolist() == [
        round(channel * 255) for channel in (blue, green, red)
    ]


# %% between the image, the surface and the world


def test_a_point_is_drawn_at_the_pixel_it_was_seen_at(scene: FoldedClothScene) -> None:
    """
    Projecting the world point seen at a pixel gives that pixel again, also where the
    depth image is half the size of the color image.
    """
    cas = scene.cas()
    cas.set(view_name=CASViews.DEPTH_IMAGE, value=scene.depth_image()[::2, ::2])
    cas.set(
        view_name=CASViews.COLOR_TO_DEPTH_RATIO,
        value=ColorToDepthRatio(horizontal=0.5, vertical=0.5),
    )
    depth = RegisteredDepthImage.from_cas(cas=cas)
    point = depth.world_point(color_pixel=Point2D(x=184, y=196))

    assert ClothEdgeAnnotator.color_pixel(point=point, depth=depth) == (184, 196)


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_the_surface_frame_stands_on_the_plane_facing_the_camera(sign: float) -> None:
    """
    The frame's origin lies on a tilted plane and its z-axis points to the camera's
    side, whichever way round the plane's equation is written.
    """
    model = sign * np.array([0.0, 0.6, 0.8, -1.5])

    frame = ClothEdgeAnnotator.surface_frame(plane=Plane(model=model.tolist()))

    assert frame[:3, 3] == pytest.approx([0.0, 0.9, 1.2])
    assert frame[:3, 2] == pytest.approx([0.0, -0.6, -0.8])
    assert frame[:3, :3] @ frame[:3, :3].T == pytest.approx(np.eye(3))
    assert np.linalg.det(frame[:3, :3]) == pytest.approx(1.0)


# %% splitting an outline into edges


def rectangle_of_points(
    *, width: float, depth: float, height: float
) -> npt.NDArray[np.float64]:
    """
    :return: Points two millimetres apart on a flat rectangle with a corner at the
        origin, one (x, y, height) per row.
    """
    x, y = np.meshgrid(np.arange(0.0, width, 0.002), np.arange(0.0, depth, 0.002))
    return np.column_stack([x.ravel(), y.ravel(), np.full(x.size, height)])


def test_an_edge_beside_the_middle_is_grasped_at_its_nearest_end() -> None:
    """
    The left side of an L-shaped cloth's narrow arm does not reach up to the level of
    the cloth's middle, so it is grasped at the end nearest to it.
    """
    narrow_arm = rectangle_of_points(width=0.3, depth=0.08, height=0.01)
    wide_arm = rectangle_of_points(width=0.2, depth=0.3, height=0.01)
    points = np.vstack([narrow_arm, wide_arm + np.array([0.3, 0.0, 0.0])])

    outline = ClothEdgeFinder().find_edges(
        points=points, hidden_outline=np.empty((0, 3))
    )

    left_edge = min(outline.edges, key=lambda edge: edge.start[0] + edge.end[0])
    assert left_edge.grasp_point == pytest.approx([0.0, 0.08], abs=0.01)


def test_edges_too_short_to_grasp_are_left_out() -> None:
    """
    The short sides of a narrow strip are no edges.
    """
    finder = ClothEdgeFinder()
    points = rectangle_of_points(width=0.3, depth=finder.shortest_edge / 2, height=0.01)

    outline = finder.find_edges(points=points, hidden_outline=np.empty((0, 3)))

    assert len(outline.edges) == 2


def test_no_points_have_no_edges() -> None:
    """
    A cloth without any measured depth has no edges.
    """
    nothing = np.empty((0, 3))

    outline = ClothEdgeFinder().find_edges(points=nothing, hidden_outline=nothing)

    assert outline.edges == []


# %% answering the query


def test_the_query_answer_holds_a_pose_per_visible_edge(
    scene: FoldedClothScene,
) -> None:
    """
    Each visible edge is answered as a pose at its grasp point whose x-axis points into
    the cloth, the way a gripper approaches it, and whose z-axis points up.
    """
    cas = cas_with_t_shirt(scene=scene)
    [annotation] = annotated_edges(cas=cas)
    annotation.edges[0].is_hidden = True
    object_designator = ObjectDesignator()

    ClothEdges2ODConverter().convert(
        annotation=annotation, cas=cas, object_designator=object_designator
    )

    visible_edges = annotation.edges[1:]
    assert object_designator.pose_source == [ClothEdge.__name__] * len(visible_edges)
    for edge, stamped in zip(visible_edges, object_designator.pose):
        assert stamped.header.frame_id == str(scene.world_frame.name)
        position, orientation = stamped.pose.position, stamped.pose.orientation
        assert [position.x, position.y, position.z] == pytest.approx(
            edge.grasp_point.to_np()[:3]
        )
        rotation = Rotation.from_quat(
            [orientation.x, orientation.y, orientation.z, orientation.w]
        ).as_matrix()
        assert rotation[:, 0] == pytest.approx(-edge.outward.to_np()[:3])
        assert rotation[:, 2] == pytest.approx([0.0, 0.0, 1.0])


def test_the_query_result_converts_edge_annotations() -> None:
    """
    The query result knows how to answer with the edges of a cloth.
    """
    assert isinstance(
        GenerateQueryResult().type_converter[ClothEdgeAnnotation],
        ClothEdges2ODConverter,
    )


# %% choosing an edge


def edge_facing_left(*, x: float, is_hidden: bool = False) -> ClothEdge:
    """
    :return: An edge at `x` that faces left.
    """
    return ClothEdge(
        start=Point3Dimensional(x, 0.0, 0.0),
        end=Point3Dimensional(x, 0.1, 0.0),
        outward=to_the_left(),
        grasp_point=Point3Dimensional(x, 0.05, 0.0),
        thickness=0.01,
        is_hidden=is_hidden,
    )


def test_the_edge_farthest_in_the_direction_is_chosen() -> None:
    """
    Of two edges facing the same way, the outer one is grasped.
    """
    outer, inner = edge_facing_left(x=0.1), edge_facing_left(x=0.2)

    annotation = ClothEdgeAnnotation(edges=[inner, outer])

    assert annotation.outermost_edge(direction=to_the_left()) is outer


def test_no_edge_is_chosen_where_none_faces() -> None:
    """
    An edge facing left is no edge to grasp from the right.
    """
    annotation = ClothEdgeAnnotation(edges=[edge_facing_left(x=0.1)])

    assert annotation.outermost_edge(direction=to_the_right()) is None


def test_an_inner_edge_does_not_stand_in_for_a_hidden_outer_one() -> None:
    """
    If the outermost edge is hidden, a visible one farther in is not offered instead.
    """
    annotation = ClothEdgeAnnotation(
        edges=[edge_facing_left(x=0.1, is_hidden=True), edge_facing_left(x=0.2)]
    )

    assert annotation.outermost_edge(direction=to_the_left()) is None


def test_no_edge_is_chosen_if_the_hidden_outline_reaches_farther() -> None:
    """
    A hidden stretch of the outline too short to be an edge still tells that the cloth
    reaches farther than its outermost visible edge.
    """
    annotation = ClothEdgeAnnotation(
        edges=[edge_facing_left(x=0.2)], hidden_outline=np.array([[0.1, 0.0, 0.0]])
    )

    assert annotation.outermost_edge(direction=to_the_left()) is None


def test_no_edge_is_chosen_if_the_visible_outline_reaches_farther() -> None:
    """
    An inner edge is not offered while the cloth is seen to end farther out, there
    without a straight edge.
    """
    annotation = ClothEdgeAnnotation(
        edges=[edge_facing_left(x=0.2)], outline=np.array([[0.1, 0.0, 0.0]])
    )

    assert annotation.outermost_edge(direction=to_the_left()) is None


def test_an_edge_is_chosen_despite_a_corner_reaching_a_little_farther() -> None:
    """
    A corner of the cloth that reaches less than the largest overhang beyond the edge
    does not keep the edge from being grasped.
    """
    edge = edge_facing_left(x=0.2)
    annotation = ClothEdgeAnnotation(edges=[edge], outline=np.array([[0.18, 0.0, 0.0]]))

    assert annotation.outermost_edge(direction=to_the_left()) is edge
