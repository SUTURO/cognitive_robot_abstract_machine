"""
Tests of the kitchen of milestone 1 and the objects it adds.

Run it from the ``suturo_pick_and_place_challenge`` folder, with ROS 2 and the ROS
workspace sourced::

    python -m pytest m1/tests/scene_test.py
"""

from __future__ import annotations

import pytest

from m1.robot_perception import ChallengeObjectClassNames
from m1.scene import KitchenScene, MeshPlacement, ObjectPlacement
from perception.robokudo_pipeline.textured_objects import TexturedObject

# %% the meshes of the objects


def textured_placements() -> list[tuple[ObjectPlacement, TexturedObject]]:
    """
    :return: Each object of the challenge setup that ``iai_objects`` has a textured
        mesh of, with the textured object the YOLO model detects it as.
    """
    scene = KitchenScene.create_challenge_setup()
    textured_class_names = {member.value for member in TexturedObject}
    return [
        (placement, TexturedObject(class_name))
        for placements in [*scene.table_objects.values(), *scene.shelf_objects]
        for placement in placements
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
