"""
Tests for picking up an object lying flat with a diagonal grasp.
"""

from __future__ import annotations

import numpy as np

from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.robots.pr2 import PR2
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    DishwasherTab,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import FixedConnection
from semantic_digital_twin.world_description.geometry import Box, Scale
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from semantic_digital_twin.world_description.world_entity import Body

# %% diagonal pick-up


def test_the_diagonal_pick_up_grasps_the_first_candidate_of_the_tab(
    pr2_world_copy: World,
) -> None:
    """
    The pick-up built by :meth:`PickUpAction.diagonal` uses the first diagonal grasp
    candidate the tab offers.
    """
    world = pr2_world_copy
    body = Body(
        name=PrefixedName(name="dishwasher_tab", prefix="pick_up_diagonal"),
        collision=ShapeCollection(
            shapes=[
                Box(
                    origin=HomogeneousTransformationMatrix3Dimensional(),
                    scale=Scale(x=0.035, y=0.026, z=0.019),
                )
            ]
        ),
    )
    tab = DishwasherTab(root=body)
    with world.modify_world():
        world.add_kinematic_structure_entity(kinematic_structure_entity=body)
        world.add_connection(
            connection=FixedConnection(
                parent=world.root,
                child=body,
                parent_T_connection_expression=HomogeneousTransformationMatrix3Dimensional(),
            )
        )
        world.add_semantic_annotation(semantic_annotation=tab)
    [robot] = world.get_semantic_annotations_by_type(semantic_annotation_type=PR2)

    pick_up = PickUpAction.diagonal(graspable=tab, arm=robot.left_arm)

    [expected, *_] = tab.default_grasp_candidates()
    np.testing.assert_allclose(
        pick_up.grasp_candidate.grasp_pose.to_np(), expected.grasp_pose.to_np()
    )
    assert pick_up.arm == robot.left_arm
