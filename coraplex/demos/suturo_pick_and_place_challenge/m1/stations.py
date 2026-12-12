"""
The fixed places the robot drives to in the pick-and-place demonstration.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

import numpy as np
from krrood_spatial_math.spatial_types import Pose, Pose2D
from semantic_digital_twin.datastructures.definitions import TorsoState
from typing_extensions import TYPE_CHECKING

from m1.scene import KitchenFurniture

if TYPE_CHECKING:
    from semantic_digital_twin.world import World

# %% where the robot stands at a piece of furniture


@dataclass(kw_only=True, frozen=True)
class FurnitureApproach:
    """
    Where the robot's base stands before a piece of furniture, and how it looks at it.
    """

    furniture: KitchenFurniture
    """
    The furniture the robot stands before.
    """

    facing_yaw: float
    """
    Which way the robot faces, about the z axis of the furniture's body.
    """

    edge_distance: float
    """
    How far the middle of the robot's base stands before the edge of the furniture, in
    meters.
    """

    leftward_offset: float = 0.0
    """
    How far left of the furniture's middle the robot stands, as the robot sees it, in
    meters.
    """

    viewing_torso_state: TorsoState = TorsoState.LOW
    """
    How far the robot raises its torso to look at the top of the furniture.
    """

    def compute_standing_pose(self, *, world: World) -> Pose2D:
        """
        :param world: The kitchen.
        :return: Where the robot's base stands on the floor, in the world frame, facing
            the furniture.
        """
        body = world.get_semantic_annotation_by_name(self.furniture).root
        box = body.collision.as_bounding_box_collection_in_frame(body).bounding_box()
        forward = np.array([np.cos(self.facing_yaw), np.sin(self.facing_yaw)])
        leftward = np.array([-forward[1], forward[0]])
        middle = np.array([box.min_x + box.max_x, box.min_y + box.max_y]) / 2
        half_size = np.array([box.max_x - box.min_x, box.max_y - box.min_y]) / 2
        middle_distance = float(np.abs(forward) @ half_size) + self.edge_distance
        position = middle - middle_distance * forward + self.leftward_offset * leftward
        return Pose2D.from_pose(
            world.transform(
                Pose.from_xyz_rpy(
                    x=position[0],
                    y=position[1],
                    yaw=self.facing_yaw,
                    reference_frame=body,
                ),
                world.root,
            )
        )


class Station(Enum):
    """
    The places the robot drives to, each before the furniture it handles objects at.
    """

    DINING_TABLE = FurnitureApproach(
        furniture=KitchenFurniture.DINING_TABLE,
        facing_yaw=np.pi,
        edge_distance=0.635,
        viewing_torso_state=TorsoState.HIGH,
    )
    """
    East of the dining table, on the open side of the room.
    """

    CUPBOARD = FurnitureApproach(
        furniture=KitchenFurniture.CUPBOARD, facing_yaw=0.0, edge_distance=1.2
    )
    """
    Before the cupboard, far enough to see its shelf layers between the open doors.
    """

    TRASH_CAN = FurnitureApproach(
        furniture=KitchenFurniture.TRASH_CAN,
        facing_yaw=np.pi,
        edge_distance=0.55,
        leftward_offset=0.2,
    )
    """
    East of the trash can, the only side with room for the robot's base, and off its
    middle to stay clear of the corner of the dining table.
    """

    SMALL_TABLE = FurnitureApproach(
        furniture=KitchenFurniture.COFFEE_TABLE, facing_yaw=np.pi, edge_distance=0.55
    )
    """
    Before the long side of the small table that faces the middle of the living room.
    """

    DISHWASHER = FurnitureApproach(
        furniture=KitchenFurniture.DISHWASHER, facing_yaw=0.0, edge_distance=1.3
    )
    """
    Before the dishwasher, out of the way of its door and of whoever opens it.
    """

    DISHWASHER_TAB = FurnitureApproach(
        furniture=KitchenFurniture.COUNTER_TOP,
        facing_yaw=0.0,
        edge_distance=0.635,
        leftward_offset=0.575,
        viewing_torso_state=TorsoState.HIGH,
    )
    """
    Before the dishwasher tab on the counter, beside the open door of the dishwasher.
    """
