"""
A home in which a robot carries out the steps of a plan.
"""

from __future__ import annotations

import math
from copy import deepcopy

import pytest
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.predefined_maps.kitchen_environment import KitchenEnvironment
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Apple,
    Bowl,
    Cereal,
    Human,
    Milk,
)
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.geometry import Scale


# %% homes
@pytest.fixture(scope="session")
def home(_hsr_world_setup: World) -> World:
    """
    The rooms of the kitchen map with an HSR and a guest in the living room and the
    operator in the kitchen.

    A bowl is on the coffee table, two boxes of cereal are on the desk, the milk is on
    the counter top and an apple in the closed refrigerator. No test may change it.
    """
    world = KitchenEnvironment().create_world()
    with world.modify_world():
        world.merge_world_at_pose(
            other=deepcopy(_hsr_world_setup),
            pose=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=1.6, y=2.0, yaw=math.pi / 2, reference_frame=world.root
            ),
        )
    with world.modify_world():
        for annotation_class, name, (x, y, z, yaw), scale in (
            (Bowl, "bowl", (4.2, 2.6, 0.48, 0), Scale(x=0.1, y=0.1, z=0.06)),
            (Cereal, "cereal", (0.1, 1.0, 0.81, 0), Scale(x=0.06, y=0.06, z=0.1)),
            (Cereal, "big_cereal", (0.1, 1.3, 0.82, 0), Scale(x=0.07, y=0.07, z=0.12)),
            (Milk, "milk", (2.6, -1.95, 0.96, 0), Scale(x=0.06, y=0.06, z=0.2)),
            (Apple, "apple", (0.8, -2.15, 0.9, 0), Scale(x=0.06, y=0.06, z=0.06)),
            (Human, "operator", (2.2, -0.9, 0.9, math.pi), Scale(x=0.3, y=0.5, z=1.8)),
            (Human, "guest", (2.0, 2.9, 0.9, -math.pi / 2), Scale(x=0.3, y=0.5, z=1.8)),
        ):
            annotation_class.create_with_new_body_in_world(
                name=name,
                world=world,
                world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    x=x, y=y, z=z, yaw=yaw, reference_frame=world.root
                ),
                parent_connection_specification=Connection6DoFSpecification(),
                scale=scale,
            )
    return world


@pytest.fixture
def home_copy(home: World) -> World:
    """
    A copy of the home that a test may change.
    """
    return deepcopy(home)
