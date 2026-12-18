"""
Tests for the T-shirt: a perceivable cloth made of a kind of fabric, known by where its
landmarks lie.
"""

from __future__ import annotations

import numpy
import pytest
from sqlalchemy import select
from sqlalchemy.orm import Session, sessionmaker

from krrood.ormatic.data_access_objects.helper import to_dao
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Point3,
    RotationMatrix,
)
from semantic_digital_twin.adapters.world_entity_kwargs_tracker import (
    WorldEntityWithIDKwargsTracker,
)
from semantic_digital_twin.reasoning.queries import annotation_class_by_label
from semantic_digital_twin.semantic_annotations.mixins import (
    IsNonRigid,
    IsPerceivable,
)
from semantic_digital_twin.semantic_annotations.exceptions import (
    LandmarkPositionUnknown,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Cloth,
    TShirt,
    TShirtLandmark,
    TShirtLandmarkPosition,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.cloth import (
    ClothElasticity,
    ClothSheet,
    Cotton,
    Fabric,
    GarmentFile,
)

# %% fixtures


@pytest.fixture
def t_shirt() -> TShirt:
    """
    :return: A T-shirt in a world of its own.
    """
    world = World.create_with_root_body("root")
    with world.modify_world():
        return TShirt.create_with_new_body_in_world(name="t_shirt", world=world)


# %% what a T-shirt is


def test_a_t_shirt_is_non_rigid(t_shirt: TShirt) -> None:
    """
    A T-shirt is declared as changing its shape.
    """
    assert isinstance(t_shirt, IsNonRigid)


def test_a_t_shirt_is_a_cloth(t_shirt: TShirt) -> None:
    """
    A T-shirt is taken hold of like any cloth, by the pinch perception found on it.
    """
    assert isinstance(t_shirt, Cloth)


def test_a_t_shirt_is_made_of_cotton(t_shirt: TShirt) -> None:
    """
    A T-shirt is made of cotton unless stated otherwise.
    """
    assert type(t_shirt.fabric) is Cotton


def test_a_t_shirt_can_be_made_of_another_fabric() -> None:
    """
    A T-shirt carries the fabric it is given, with that fabric's own values.
    """
    fabric = Fabric(
        elasticity=ClothElasticity(young_modulus=1e4),
        thickness=1e-3,
    )
    world = World.create_with_root_body("root")
    with world.modify_world():
        t_shirt = TShirt.get_annotation_specification(
            "t_shirt",
            TShirt.get_default_root_kinematic_structure_entity_specification(),
            annotation_kwargs={"fabric": fabric},
        ).spawn(world)

    assert t_shirt.fabric == fabric


# %% perception


def test_a_t_shirt_is_perceivable(t_shirt: TShirt) -> None:
    """
    A T-shirt is declared as something perception can report.
    """
    assert isinstance(t_shirt, IsPerceivable)


def test_a_perception_label_naming_a_t_shirt_resolves_to_the_annotation() -> None:
    """
    A label from perception holding the class name is resolved to the T-shirt.
    """
    assert annotation_class_by_label("tshirt_white") is TShirt


# %% persistence


def test_a_t_shirt_keeps_its_fabric_after_a_database_roundtrip(
    t_shirt: TShirt, in_memory_session_maker: sessionmaker[Session]
) -> None:
    """
    The fabric is stored with the T-shirt and restored from the database.
    """
    stored_t_shirt = to_dao(t_shirt)
    with in_memory_session_maker() as session:
        session.add(stored_t_shirt)
        session.commit()
        session.expunge_all()
        restored = session.scalar(select(type(stored_t_shirt))).from_dao()

    assert restored.fabric == t_shirt.fabric


def test_a_t_shirt_keeps_its_fabric_after_a_json_roundtrip(t_shirt: TShirt) -> None:
    """
    The fabric travels with the T-shirt when it is serialized, as worlds do to
    synchronize.
    """
    serialized = t_shirt.to_json()
    tracker = WorldEntityWithIDKwargsTracker.from_world(t_shirt._world)

    restored = TShirt.from_json(data=serialized, **tracker.create_kwargs())

    assert restored.fabric == t_shirt.fabric


def test_a_t_shirt_keeps_its_cloth_sheet_after_a_json_roundtrip(
    t_shirt: TShirt,
) -> None:
    """
    The sheet travels with the T-shirt when it is serialized, as worlds do to
    synchronize.
    """
    surface = GarmentFile.T_SHIRT.create_surface(
        world_T_garment=HomogeneousTransformationMatrix()
    )
    with t_shirt._world.modify_world():
        t_shirt.add_simulator_property(
            ClothSheet(name=t_shirt.name.name, surface=surface, mass=0.255)
        )
    serialized = t_shirt.to_json()
    tracker = WorldEntityWithIDKwargsTracker.from_world(t_shirt._world)

    restored = TShirt.from_json(data=serialized, **tracker.create_kwargs())

    assert (
        restored.get_simulator_property_of_type(ClothSheet).mass
        == t_shirt.get_simulator_property_of_type(ClothSheet).mass
    )
    assert (
        restored.get_simulator_property_of_type(ClothSheet).fabric
        == t_shirt.get_simulator_property_of_type(ClothSheet).fabric
    )
    assert numpy.allclose(
        restored.get_simulator_property_of_type(ClothSheet).starting_surface.vertices,
        t_shirt.get_simulator_property_of_type(ClothSheet).starting_surface.vertices,
    )


def test_a_t_shirt_keeps_its_cloth_sheet_after_a_database_roundtrip(
    t_shirt: TShirt, in_memory_session_maker: sessionmaker[Session]
) -> None:
    """
    The sheet is stored with the T-shirt and restored from the database.
    """
    surface = GarmentFile.T_SHIRT.create_surface(
        world_T_garment=HomogeneousTransformationMatrix()
    )
    with t_shirt._world.modify_world():
        t_shirt.add_simulator_property(
            ClothSheet(name=t_shirt.name.name, surface=surface, mass=0.255)
        )
    stored_t_shirt = to_dao(t_shirt)
    with in_memory_session_maker() as session:
        session.add(stored_t_shirt)
        session.commit()
        session.expunge_all()
        restored = session.scalar(select(type(stored_t_shirt))).from_dao()

    assert (
        restored.get_simulator_property_of_type(ClothSheet).mass
        == t_shirt.get_simulator_property_of_type(ClothSheet).mass
    )
    assert (
        restored.get_simulator_property_of_type(ClothSheet).fabric
        == t_shirt.get_simulator_property_of_type(ClothSheet).fabric
    )


# %% landmarks


@pytest.fixture
def observation(t_shirt: TShirt) -> list[TShirtLandmarkPosition]:
    """
    :return: The shoulders and the hem corners of the T-shirt, seen lying spread out
        with its left shoulder at the origin of its world.
    """
    root = t_shirt._world.root
    return [
        TShirtLandmarkPosition(
            landmark=landmark, position=Point3(x, y, 0.0, reference_frame=root)
        )
        for landmark, x, y in [
            (TShirtLandmark.RIGHT_HEM, -0.6, -0.4),
            (TShirtLandmark.RIGHT_SHOULDER, 0.0, -0.4),
            (TShirtLandmark.LEFT_SHOULDER, 0.0, 0.0),
            (TShirtLandmark.LEFT_HEM, -0.6, 0.0),
        ]
    ]


@pytest.fixture
def observed_t_shirt(
    t_shirt: TShirt, observation: list[TShirtLandmarkPosition]
) -> TShirt:
    """
    :return: The T-shirt, with the landmarks of :func:`observation` recorded.
    """
    with t_shirt._world.modify_world():
        t_shirt.update_landmark_positions(landmark_positions=observation)
    return t_shirt


def observed_position(
    observation: list[TShirtLandmarkPosition], landmark: TShirtLandmark
) -> Point3:
    """
    :param observation: Landmarks an observation saw.
    :param landmark: One of them.
    :return: Where the observation saw it.
    """
    [position] = [
        landmark_position.position
        for landmark_position in observation
        if landmark_position.landmark is landmark
    ]
    return position


def test_a_t_shirt_knows_a_landmark_where_it_was_recorded(
    observed_t_shirt: TShirt, observation: list[TShirtLandmarkPosition]
) -> None:
    """
    Every recorded landmark lies where it was recorded.
    """
    for landmark_position in observation:
        known = observed_t_shirt.landmark_position(landmark=landmark_position.landmark)
        assert known.position is landmark_position.position


def test_recording_landmarks_forgets_the_ones_left_out(
    observed_t_shirt: TShirt, observation: list[TShirtLandmarkPosition]
) -> None:
    """
    A landmark left out when the positions are recorded again is no longer known.
    """
    kept = [
        landmark_position
        for landmark_position in observation
        if landmark_position.landmark is not TShirtLandmark.LEFT_HEM
    ]
    with observed_t_shirt._world.modify_world():
        observed_t_shirt.update_landmark_positions(landmark_positions=kept)

    with pytest.raises(LandmarkPositionUnknown):
        observed_t_shirt.landmark_position(landmark=TShirtLandmark.LEFT_HEM)


def test_recorded_landmarks_are_kept_in_the_order_of_the_outline(
    observed_t_shirt: TShirt, observation: list[TShirtLandmarkPosition]
) -> None:
    """
    However they are recorded, the landmarks follow the outline of the T-shirt.
    """
    with observed_t_shirt._world.modify_world():
        observed_t_shirt.update_landmark_positions(
            landmark_positions=list(reversed(observation))
        )

    assert [
        landmark_position.landmark
        for landmark_position in observed_t_shirt.landmark_positions
    ] == sorted(
        (landmark_position.landmark for landmark_position in observation),
        key=list(TShirtLandmark).index,
    )


def test_a_landmark_nobody_saw_is_unknown(t_shirt: TShirt) -> None:
    """
    A T-shirt nobody observed has no landmark position to ask for.
    """
    with pytest.raises(LandmarkPositionUnknown):
        t_shirt.landmark_position(landmark=TShirtLandmark.LEFT_HEM)


def test_a_t_shirt_keeps_its_landmarks_after_a_json_roundtrip(
    observed_t_shirt: TShirt, observation: list[TShirtLandmarkPosition]
) -> None:
    """
    The landmarks travel with the T-shirt when it is serialized, as worlds do to
    synchronize.
    """
    serialized = observed_t_shirt.to_json()
    tracker = WorldEntityWithIDKwargsTracker.from_world(observed_t_shirt._world)

    restored = TShirt.from_json(data=serialized, **tracker.create_kwargs())

    for landmark_position in observation:
        copied = restored.landmark_position(landmark=landmark_position.landmark)
        assert numpy.allclose(
            copied.position.to_np(), landmark_position.position.to_np()
        )


def test_a_t_shirt_keeps_its_landmarks_after_a_database_roundtrip(
    observed_t_shirt: TShirt,
    observation: list[TShirtLandmarkPosition],
    in_memory_session_maker: sessionmaker[Session],
) -> None:
    """
    The landmarks are stored with the T-shirt and restored from the database.
    """
    stored_t_shirt = to_dao(observed_t_shirt)
    with in_memory_session_maker() as session:
        session.add(stored_t_shirt)
        session.commit()
        session.expunge_all()
        restored = session.scalar(select(type(stored_t_shirt))).from_dao()

    assert [
        landmark_position.landmark for landmark_position in restored.landmark_positions
    ] == [landmark_position.landmark for landmark_position in observation]
    for restored_position, landmark_position in zip(
        restored.landmark_positions, observation
    ):
        assert numpy.allclose(
            restored_position.position.to_np(), landmark_position.position.to_np()
        )


# %% grasping at landmarks


@pytest.mark.parametrize("yaw", [0.0, 0.7], ids=["closing across", "closing turned"])
def test_a_landmark_grasp_closes_past_the_landmark_turned_as_asked(
    observed_t_shirt: TShirt, observation: list[TShirtLandmarkPosition], yaw: float
) -> None:
    """
    A grasp at a landmark is turned as the plan asks and closes the pinch depth past the
    landmark along its approach.
    """
    world = observed_t_shirt._world
    orientation = RotationMatrix.from_rpy(
        pitch=numpy.pi / 2, yaw=yaw, reference_frame=world.root
    )

    grasp = observed_t_shirt.landmark_grasp(
        landmark=TShirtLandmark.LEFT_HEM, orientation=orientation
    )

    world_T_grasp = grasp.world_T_grasp.to_np()
    approach = orientation.to_np()[:3, 0]
    landmark = observed_position(observation, TShirtLandmark.LEFT_HEM).to_np()[:3]
    assert numpy.allclose(
        world_T_grasp[:3, 3], landmark + approach * observed_t_shirt.pinch_depth
    )
    assert numpy.allclose(world_T_grasp[:3, :3], orientation.to_np()[:3, :3])


def test_a_landmark_grasp_is_placed_where_the_landmark_was_last_seen(
    observed_t_shirt: TShirt,
) -> None:
    """
    A grasp asked for after the landmark was seen elsewhere goes where it was seen last.
    """
    world = observed_t_shirt._world
    moved_hem = Point3(-0.2, 0.3, 0.05, reference_frame=world.root)
    with world.modify_world():
        observed_t_shirt.update_landmark_positions(
            landmark_positions=[
                TShirtLandmarkPosition(
                    landmark=TShirtLandmark.LEFT_HEM, position=moved_hem
                )
            ]
        )
    orientation = RotationMatrix.from_rpy(
        pitch=numpy.pi / 2, reference_frame=world.root
    )

    grasp = observed_t_shirt.landmark_grasp(
        landmark=TShirtLandmark.LEFT_HEM, orientation=orientation
    )

    assert numpy.allclose(
        grasp.world_T_grasp.to_np()[:3, 3],
        moved_hem.to_np()[:3]
        + orientation.to_np()[:3, 0] * observed_t_shirt.pinch_depth,
    )


def test_a_grasp_at_an_unknown_landmark_is_refused(t_shirt: TShirt) -> None:
    """
    A landmark nobody saw offers no grasp.
    """
    with pytest.raises(LandmarkPositionUnknown):
        t_shirt.landmark_grasp(
            landmark=TShirtLandmark.LEFT_HEM,
            orientation=RotationMatrix(reference_frame=t_shirt._world.root),
        )
