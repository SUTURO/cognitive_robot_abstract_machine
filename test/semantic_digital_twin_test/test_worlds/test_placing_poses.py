"""
Finding where an object can be put down on furniture and let go above a trash can.
"""

from __future__ import annotations

import numpy as np
import pytest
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Pose3Dimensional,
)
from semantic_digital_twin.reasoning.placing_poses import PlacingPoseFinder
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Bowl,
    Milk,
    Table,
    TrashCan,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.geometry import Scale


# %% a room with furniture
@pytest.fixture
def furnished_world() -> World:
    """
    A table around the origin, a lower one 3 m along the x-axis with a bowl in its
    middle, a trash can and a box of milk on the floor.
    """
    world = World.create_with_root_body(root_body_name="root")
    with world.modify_world():
        for annotation_class, name, (x, y, z), scale in (
            (Table, "table", (0, 0, 0.7), Scale(x=1.0, y=1.0, z=0.1)),
            (Table, "low_table", (3, 0, 0.4), Scale(x=0.6, y=0.6, z=0.1)),
            (Bowl, "bowl", (3, 0, 0.5), Scale(x=0.1, y=0.1, z=0.1)),
            (TrashCan, "trash_can", (0, 3, 0.25), Scale(x=0.3, y=0.4, z=0.5)),
            (Milk, "milk", (0, -3, 0.1), Scale(x=0.06, y=0.08, z=0.2)),
        ):
            annotation_class.create_with_new_body_in_world(
                name=name,
                world=world,
                scale=scale,
                world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    x=x, y=y, z=z, reference_frame=world.root
                ),
            )
    return world


# %% on furniture
def test_object_is_put_as_close_to_the_robot_as_the_edges_allow(
    furnished_world: World,
) -> None:
    """
    The milk can turn on the spot without reaching over the edge.
    """
    table = furnished_world.get_semantic_annotation_by_name(name="table")
    milk = furnished_world.get_semantic_annotation_by_name(name="milk")
    near = Pose3Dimensional.from_xyz_rpy(x=-2, reference_frame=furnished_world.root)
    finder = PlacingPoseFinder()

    pose = finder.find_pose_on_surfaces(item=milk, surfaces=[table], near=near)

    distance_to_edge = np.hypot(0.06, 0.08) / 2 + finder.edge_clearance
    assert pose.to_np()[:3, 3] == pytest.approx(
        [-0.5 + distance_to_edge, 0, 0.75 + 0.1], abs=5e-3
    )


def test_object_is_put_beside_what_stands_on_the_surface(
    furnished_world: World,
) -> None:
    """
    The bowl is closer to where the object would go than any free spot.
    """
    low_table = furnished_world.get_semantic_annotation_by_name(name="low_table")
    milk = furnished_world.get_semantic_annotation_by_name(name="milk")
    near = Pose3Dimensional.from_xyz_rpy(x=3, reference_frame=furnished_world.root)
    finder = PlacingPoseFinder()

    pose = finder.find_pose_on_surfaces(item=milk, surfaces=[low_table], near=near)

    distance_to_bowl = 0.05 + np.hypot(0.06, 0.08) / 2 + finder.edge_clearance
    offset = np.abs(pose.to_np()[:2, 3] - [3, 0])
    assert offset.max() == pytest.approx(distance_to_bowl, abs=5e-3)


def test_object_is_put_on_the_closest_surface(furnished_world: World) -> None:
    """
    The order in which the surfaces are given does not matter.
    """
    table, low_table = (
        furnished_world.get_semantic_annotation_by_name(name=name)
        for name in ("table", "low_table")
    )
    milk = furnished_world.get_semantic_annotation_by_name(name="milk")
    near = Pose3Dimensional.from_xyz_rpy(x=4, reference_frame=furnished_world.root)
    finder = PlacingPoseFinder()

    pose = finder.find_pose_on_surfaces(
        item=milk, surfaces=[table, low_table], near=near
    )

    expected_pose = finder.find_pose_on_surface(item=milk, surface=low_table, near=near)
    assert pose.to_np() == pytest.approx(expected_pose.to_np())


def test_object_wider_than_the_surface_does_not_fit(furnished_world: World) -> None:
    """
    The large table would have to stand on the small one.
    """
    table, low_table = (
        furnished_world.get_semantic_annotation_by_name(name=name)
        for name in ("table", "low_table")
    )

    pose = PlacingPoseFinder().find_pose_on_surfaces(
        item=table,
        surfaces=[low_table],
        near=Pose3Dimensional(reference_frame=furnished_world.root),
    )

    assert pose is None


# %% above a trash can
def test_object_is_let_go_above_the_middle_of_a_trash_can(
    furnished_world: World,
) -> None:
    """
    The hand stays out of the trash can.
    """
    trash_can = furnished_world.get_semantic_annotation_by_name(name="trash_can")
    milk = furnished_world.get_semantic_annotation_by_name(name="milk")
    finder = PlacingPoseFinder()

    pose = finder.find_pose_above_trash_can(item=milk, trash_can=trash_can)

    assert pose.to_np()[:3, 3] == pytest.approx(
        [0, 3, 0.5 + finder.rim_clearance + 0.1]
    )
