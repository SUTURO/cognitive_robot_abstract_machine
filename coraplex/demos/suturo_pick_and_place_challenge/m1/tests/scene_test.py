"""
Tests of the kitchen of milestone 1 and the objects it adds.

Run it from the ``suturo_pick_and_place_challenge`` folder, with ROS 2 and the ROS
workspace sourced::

    python -m pytest m1/tests/scene_test.py
"""

from __future__ import annotations

import pytest

from m1.robot_perception import ChallengeObjectClassNames
from m1.scene import ChallengeObject, KitchenScene, MeshPlacement, ObjectPlacement
from perception.robokudo_pipeline.textured_objects import TexturedObject

# %% the meshes of the objects


def textured_placements() -> list[tuple[ObjectPlacement, TexturedObject]]:
    """
    :return: Each object of the challenge setup that ``iai_objects`` has a textured
        mesh of, with the textured object the YOLO model detects it as, except the
        mayonnaise, which is shaped like the milk pack.
    """
    scene = KitchenScene.create_challenge_setup()
    textured_class_names = {member.value for member in TexturedObject}
    return [
        (placement, TexturedObject(class_name))
        for placements in [*scene.table_objects.values(), *scene.shelf_objects]
        for placement in placements
        if placement.body_name is not ChallengeObject.MAYONNAISE
        for member in ChallengeObjectClassNames
        if member.value.challenge_object is placement.body_name
        for class_name in member.value.class_names
        if class_name in textured_class_names
    ]


@pytest.mark.parametrize(
    ("placement", "textured_object"),
    textured_placements(),
    ids=lambda value: (
        str(value.body_name) if isinstance(value, ObjectPlacement) else ""
    ),
)
def test_object_looks_like_its_textured_mesh(
    placement: ObjectPlacement, textured_object: TexturedObject
) -> None:
    """
    An object of the challenge that ``iai_objects`` has a textured mesh of is built from
    that mesh.
    """
    assert isinstance(placement, MeshPlacement)
    assert placement.mesh_file == textured_object.mesh_file


def test_object_is_built_without_its_texture() -> None:
    """
    MuJoCo reads no JPEG texture, so every object of the challenge setup is built from
    an untextured copy of its mesh.
    """
    scene = KitchenScene.create_challenge_setup()
    placements = [
        placement
        for placements in [*scene.table_objects.values(), *scene.shelf_objects]
        for placement in placements
    ]
    textured_shapes = [
        placement.body_name
        for placement in placements
        for shape in placement.create_body_specification().shapes
        if shape.is_textured
    ]
    assert textured_shapes == []


# %% the shelf


def test_cola_stands_on_the_shelf_as_a_fanta_can() -> None:
    """
    ``iai_objects`` has no mesh of a cola can, so the cola on the shelf is shaped like
    the Fanta can.
    """
    scene = KitchenScene.create_challenge_setup()
    [cola] = [
        placement
        for placements in scene.shelf_objects
        for placement in placements
        if placement.body_name is ChallengeObject.COLA
    ]
    assert isinstance(cola, MeshPlacement)
    assert cola.mesh_file == TexturedObject.SODA_FANTA_CAN_ZERO.mesh_file


def test_mayonnaise_stands_on_the_small_table_as_a_milk_pack() -> None:
    """
    MuJoCo tips the mesh of the mayonnaise bottle over on its rounded bottom, so the
    mayonnaise is shaped like the milk pack.
    """
    scene = KitchenScene.create_challenge_setup()
    [mayonnaise] = [
        placement
        for placements in scene.table_objects.values()
        for placement in placements
        if placement.body_name is ChallengeObject.MAYONNAISE
    ]
    assert isinstance(mayonnaise, MeshPlacement)
    assert (
        mayonnaise.mesh_file == TexturedObject.MILK_MILSANI_PACK_LACTOSEFREE.mesh_file
    )
