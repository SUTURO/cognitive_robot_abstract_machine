"""
Tests for cloth, taken hold of where perception last found to pinch it.
"""

from __future__ import annotations

import numpy
import pytest

from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix, Pose
from semantic_digital_twin.adapters.world_entity_kwargs_tracker import (
    WorldEntityWithIDKwargsTracker,
)
from semantic_digital_twin.semantic_annotations.exceptions import PinchNotPerceived
from semantic_digital_twin.semantic_annotations.mixins import IsNonRigid
from semantic_digital_twin.semantic_annotations.semantic_annotations import Cloth
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.world import World

# %% fixtures


@pytest.fixture
def cloth() -> Cloth:
    """
    :return: A cloth without collision geometry, away from the origin of its world.
    """
    world = World.create_with_root_body("root")
    body = BodySpecification(
        name="cloth", connection_specification=Connection6DoFSpecification()
    ).spawn(
        world,
        parent_T_self=HomogeneousTransformationMatrix.from_xyz_rpy(x=0.5, yaw=0.4),
    )
    with world.modify_world():
        cloth = Cloth(root=body)
        world.add_semantic_annotation(cloth)
    return cloth


@pytest.fixture
def pinch_pose(cloth: Cloth) -> Pose:
    """
    :return: A pinch approaching the cloth straight down, in its world frame.
    """
    return Pose.from_xyz_rpy(
        x=0.6,
        y=0.1,
        z=0.35,
        yaw=0.3,
        pitch=numpy.pi / 2,
        reference_frame=cloth._world.root,
    )


@pytest.fixture
def perceived_cloth(cloth: Cloth, pinch_pose: Pose) -> Cloth:
    """
    :return: The cloth, with the pinch perception found on it.
    """
    with cloth._world.modify_world():
        cloth.update_pinch_pose(pinch_pose=pinch_pose)
    return cloth


# %% what a cloth is


def test_a_cloth_is_non_rigid(cloth: Cloth) -> None:
    """
    A cloth is declared as changing its shape.
    """
    assert isinstance(cloth, IsNonRigid)


# %% recording the pinch


def test_a_cloth_records_the_pinch_perception_found(
    cloth: Cloth, pinch_pose: Pose
) -> None:
    """
    The pinch perception found is recorded on the cloth.
    """
    with cloth._world.modify_world():
        cloth.update_pinch_pose(pinch_pose=pinch_pose)

    assert cloth.pinch_pose is pinch_pose


def test_a_cloth_keeps_its_pinch_after_a_json_roundtrip(
    perceived_cloth: Cloth, pinch_pose: Pose
) -> None:
    """
    The pinch travels with the cloth when it is serialized, as worlds do to synchronize.
    """
    serialized = perceived_cloth.to_json()
    tracker = WorldEntityWithIDKwargsTracker.from_world(perceived_cloth._world)

    restored = Cloth.from_json(data=serialized, **tracker.create_kwargs())

    assert numpy.allclose(restored.pinch_pose.to_np(), pinch_pose.to_np())


# %% the grasps a cloth offers


def test_a_cloth_perception_found_no_pinch_on_offers_no_grasp(cloth: Cloth) -> None:
    """
    Without a pinch perception found, there is nowhere to take hold of the cloth.
    """
    assert cloth.grasp_candidates() == []


def test_a_cloth_perception_found_no_pinch_on_is_not_pinched(cloth: Cloth) -> None:
    """
    Asking for the pinch before perception found one is a mistake of the caller.
    """
    with pytest.raises(PinchNotPerceived):
        cloth.pinch_grasp()


def test_the_grasps_a_cloth_offers_are_its_pinch_both_ways_round(
    perceived_cloth: Cloth,
) -> None:
    """
    A perceived cloth offers its pinch, then the same pinch turned half a turn.
    """
    [grasp, turned] = perceived_cloth.grasp_candidates()

    for offered, expected in [
        (grasp, perceived_cloth.pinch_grasp()),
        (turned, perceived_cloth.pinch_grasp(turned_about_approach=True)),
    ]:
        assert numpy.allclose(offered.grasp_pose.to_np(), expected.grasp_pose.to_np())


def test_the_grasps_on_a_cloth_are_on_that_cloth(perceived_cloth: Cloth) -> None:
    """
    Both grasps a perceived cloth offers take hold of the cloth itself.
    """
    graspables = [grasp.graspable for grasp in perceived_cloth.grasp_candidates()]

    assert graspables == [perceived_cloth, perceived_cloth]


def test_the_fingers_close_the_pinch_depth_past_the_perceived_pinch(
    perceived_cloth: Cloth, pinch_pose: Pose
) -> None:
    """
    The grasp moves along its approach, into the cloth, by the pinch depth.
    """
    [grasp, _] = perceived_cloth.grasp_candidates()

    approach = pinch_pose.rotation_matrix.x_vector()
    expected_position = pinch_pose.position + approach * perceived_cloth.pinch_depth
    distance = grasp.world_T_grasp.position.euclidean_distance(expected_position)
    assert float(distance) == pytest.approx(0.0)


def test_the_second_grasp_closes_along_the_same_line_from_the_other_side(
    perceived_cloth: Cloth,
) -> None:
    """
    Turned half a turn about its approach, the second grasp keeps the first one's
    position, approach and closing line, but closes the other way along it.
    """
    [grasp, turned] = perceived_cloth.grasp_candidates()

    world_T_grasp = grasp.world_T_grasp
    world_T_turned = turned.world_T_grasp
    grasp_rotation = world_T_grasp.rotation_matrix
    turned_rotation = world_T_turned.rotation_matrix
    assert float(
        world_T_turned.position.euclidean_distance(world_T_grasp.position)
    ) == pytest.approx(0.0)
    assert float(
        turned_rotation.x_vector().dot(grasp_rotation.x_vector())
    ) == pytest.approx(1.0)
    assert float(
        turned_rotation.y_vector().dot(grasp_rotation.y_vector())
    ) == pytest.approx(-1.0)


def test_a_grasp_on_a_cloth_stays_where_it_was_perceived_when_the_cloth_moves(
    perceived_cloth: Cloth, pinch_pose: Pose
) -> None:
    """
    The root of a cloth does not follow the cloth, so moving it leaves the perceived
    pinch where perception saw it.
    """
    perceived_cloth.root.parent_connection.origin = (
        HomogeneousTransformationMatrix.from_xyz_rpy(
            x=-0.4, y=0.2, reference_frame=perceived_cloth._world.root
        )
    )

    [grasp, _] = perceived_cloth.grasp_candidates()

    expected_position = (
        pinch_pose.position
        + pinch_pose.rotation_matrix.x_vector() * perceived_cloth.pinch_depth
    )
    distance = grasp.world_T_grasp.position.euclidean_distance(expected_position)
    assert float(distance) == pytest.approx(0.0)
