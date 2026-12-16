"""
Tests for marking every hypothesis that stands in the queried room.

The pipeline perceives into a world with two known rooms.
"""

from __future__ import annotations

# %% Imports
import pytest
from py_trees.common import Status
from robokudo.annotators.gpsr.filter_objects_by_region import FilterObjectsByRegion
from robokudo.types.annotation import PoseAnnotation
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)

from ._gpsr_scene import GpsrScene
from ._room_world import TwoRoomWorld

# %% the world with the rooms


@pytest.fixture
def rooms() -> TwoRoomWorld:
    """
    :return: The two rooms the pipeline's world holds.
    """
    return TwoRoomWorld()


# %% queried room


def test_object_in_the_queried_room_is_marked(
    scene: GpsrScene, rooms: TwoRoomWorld
) -> None:
    """
    Object in the queried room is marked.
    """
    scene.query.obj.location = rooms.kitchen_name
    annotator = FilterObjectsByRegion()
    scene.place_in_pipeline(annotator, world=rooms.build())
    cup = scene.add_object(position=[2.0, 1.0, 0.0])

    status = annotator.update()

    assert status == Status.SUCCESS
    assert scene.locations_of(cup) == [rooms.kitchen_name]


def test_object_in_another_room_is_not_marked(
    scene: GpsrScene, rooms: TwoRoomWorld
) -> None:
    """
    Object in another room is not marked.
    """
    scene.query.obj.location = rooms.kitchen_name
    annotator = FilterObjectsByRegion()
    scene.place_in_pipeline(annotator, world=rooms.build())
    cup = scene.add_object(position=[5.0, 1.0, 0.0])

    annotator.update()

    assert scene.locations_of(cup) == []


def test_human_in_the_queried_room_is_marked(
    scene: GpsrScene, rooms: TwoRoomWorld
) -> None:
    """
    Human in the queried room is marked.
    """
    scene.query.obj.location = rooms.office_name
    annotator = FilterObjectsByRegion()
    scene.place_in_pipeline(annotator, world=rooms.build())
    human_hypothesis = scene.add_human(position=[5.0, 1.0, 0.0])

    annotator.update()

    assert scene.locations_of(human_hypothesis) == [rooms.office_name]


def test_pose_is_used_like_a_position(
    scene: GpsrScene, rooms: TwoRoomWorld
) -> None:
    """
    Pose is used like a position.
    """
    scene.query.obj.location = rooms.kitchen_name
    annotator = FilterObjectsByRegion()
    scene.place_in_pipeline(annotator, world=rooms.build())
    cup = scene.add_object(
        PoseAnnotation(translation=[2.0, 1.0, 0.0], rotation=[0.0, 0.0, 0.0, 1.0])
    )

    annotator.update()

    assert scene.locations_of(cup) == [rooms.kitchen_name]


def test_object_on_the_room_border_is_in_the_room(
    scene: GpsrScene, rooms: TwoRoomWorld
) -> None:
    """
    Object on the room border is in the room.
    """
    scene.query.obj.location = rooms.kitchen_name
    annotator = FilterObjectsByRegion()
    scene.place_in_pipeline(annotator, world=rooms.build())
    cup = scene.add_object(position=[0.0, 1.0, 0.0])

    annotator.update()

    assert scene.locations_of(cup) == [rooms.kitchen_name]


def test_height_does_not_decide_the_room(
    scene: GpsrScene, rooms: TwoRoomWorld
) -> None:
    """
    Height does not decide the room.
    """
    scene.query.obj.location = rooms.kitchen_name
    annotator = FilterObjectsByRegion()
    scene.place_in_pipeline(annotator, world=rooms.build())
    cup_on_shelf = scene.add_object(position=[2.0, 1.0, 2.0])

    annotator.update()

    assert scene.locations_of(cup_on_shelf) == [rooms.kitchen_name]


def test_position_is_taken_from_the_camera_into_the_world(
    rooms: TwoRoomWorld,
) -> None:
    """
    Position is taken from the camera into the world.
    """
    scene = GpsrScene(
        world_T_camera=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(x=3.0, y=0.0)
    )
    scene.query.obj.location = rooms.kitchen_name
    annotator = FilterObjectsByRegion()
    scene.place_in_pipeline(annotator, world=rooms.build())
    cup_in_kitchen = scene.add_object(position=[0.5, 1.0, 0.0])
    cup_in_office = scene.add_object(position=[2.0, 1.0, 0.0])

    annotator.update()

    assert scene.locations_of(cup_in_kitchen) == [rooms.kitchen_name]
    assert scene.locations_of(cup_in_office) == []


def test_hypothesis_without_position_is_not_marked(
    scene: GpsrScene, rooms: TwoRoomWorld
) -> None:
    """
    Hypothesis without position is not marked.
    """
    scene.query.obj.location = rooms.kitchen_name
    annotator = FilterObjectsByRegion()
    scene.place_in_pipeline(annotator, world=rooms.build())
    cup = scene.add_object()

    annotator.update()

    assert scene.locations_of(cup) == []


# %% no room to filter by


def test_unknown_room_marks_nothing(
    scene: GpsrScene, rooms: TwoRoomWorld
) -> None:
    """
    Unknown room marks nothing.
    """
    scene.query.obj.location = "garden"
    annotator = FilterObjectsByRegion()
    scene.place_in_pipeline(annotator, world=rooms.build())
    cup = scene.add_object(position=[2.0, 1.0, 0.0])

    status = annotator.update()

    assert status == Status.SUCCESS
    assert scene.locations_of(cup) == []


def test_query_without_room_marks_nothing(
    scene: GpsrScene, rooms: TwoRoomWorld
) -> None:
    """
    Query without room marks nothing.
    """
    annotator = FilterObjectsByRegion()
    scene.place_in_pipeline(annotator, world=rooms.build())
    cup = scene.add_object(position=[2.0, 1.0, 0.0])

    status = annotator.update()

    assert status == Status.SUCCESS
    assert scene.locations_of(cup) == []


def test_cas_without_query_marks_nothing(
    scene: GpsrScene, rooms: TwoRoomWorld
) -> None:
    """
    CAS without query marks nothing.
    """
    scene.query = None
    annotator = FilterObjectsByRegion()
    scene.place_in_pipeline(annotator, world=rooms.build())
    cup = scene.add_object(position=[2.0, 1.0, 0.0])

    status = annotator.update()

    assert status == Status.SUCCESS
    assert scene.locations_of(cup) == []
