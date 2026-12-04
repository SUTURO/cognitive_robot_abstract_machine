"""
The HSR drives around the west end of the kitchen island of the kitchen lab, from its
south side to its north side; see the README for how to run it.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from coraplex.demonstrations import RobotDemonstration
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import KinematicallySimulatedPlanExecutor
from coraplex.robot_plans.actions.core.navigation import NavigateAction
from cramph.composites import Sequence
from cramph.context import ContextExtension, StatechartContext
from cramph.statechart import Statechart
from krrood.patterns.called_positionally import called_positionally
from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix, Pose2D
from semantic_digital_twin.predefined_maps.kitchen_environment import (
    KitchenEnvironment,
)
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    KitchenIsland,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world import World

# %% the demonstration


@dataclass(kw_only=True)
class IslandCornerDemonstration(RobotDemonstration):
    """
    The HSR drives from the south side of the kitchen island to its south-west corner,
    and from there around the west end of the island to its north side, where it faces
    east along the island.

    Both goals keep :attr:`island_clearance` from the island.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The robot that drives around the island.
    """

    ros_node_name: str = "hsr_pumas_navigation_demo"
    """
    The name of the ROS node the demonstration runs as.
    """

    island_clearance: float = 0.8
    """
    How far the goals lie from the island, in meters, more than the 0.6 m the safety
    limiter of the real HSR stops at.
    """

    robot_start: HomogeneousTransformationMatrix = field(
        default_factory=lambda: HomogeneousTransformationMatrix.from_xyz_rpy(
            x=2.3, y=-1.0, yaw=np.pi / 2
        )
    )
    """
    Where the robot starts in a simulated run: south of the island, between the counter
    and the island, facing north.
    """

    map_T_scene: HomogeneousTransformationMatrix = field(
        default_factory=lambda: HomogeneousTransformationMatrix.from_xyz_rpy(
            x=0.44, y=0.14, yaw=-0.058
        )
    )
    """
    Where the kitchen lies in the map frame of the laser map ``apartment_master1``, as
    fitted for the kitchen to sofa demo; see the README.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        """
        :return: The HSR at :attr:`robot_start`.
        """
        return RobotSpecification(
            semantic_annotation_type=self.used_robot,
            odometry_T_robot_start=self.robot_start,
        )

    @called_positionally
    def is_scene_populated(self, world: World) -> bool:
        return bool(world.get_semantic_annotations_by_type(KitchenIsland))

    @called_positionally
    def build_context_extensions(self, world: World) -> list[ContextExtension]:
        return [
            RobotAccess(
                robot=world.get_semantic_annotations_by_type(self.used_robot)[0]
            )
        ]

    @called_positionally
    def build_statechart(self, context: StatechartContext) -> Statechart:
        """
        Drive to the south-west corner of the island, then around its west end to its
        north side.
        """
        [island] = context.world.get_semantic_annotations_by_type(KitchenIsland)
        kitchen = island.root.parent_connection.parent
        outline = island.as_bounding_box_collection_in_frame(kitchen).bounding_box()
        west_of_island = outline.min_x - self.island_clearance
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    NavigateAction(
                        planar_goal_pose=Pose2D.from_xy_yaw(
                            x=west_of_island,
                            y=outline.min_y - self.island_clearance,
                            yaw=np.pi / 2,
                            reference_frame=kitchen,
                        )
                    ),
                    NavigateAction(
                        planar_goal_pose=Pose2D.from_xy_yaw(
                            x=west_of_island,
                            y=outline.max_y + self.island_clearance,
                            yaw=0.0,
                            reference_frame=kitchen,
                        )
                    ),
                ]
            )
        )
        return statechart


# %% running it


def main(demonstration: IslandCornerDemonstration | None = None) -> World:
    """
    Run the demonstration.

    :param demonstration: The demonstration to run, by default a kinematically simulated
        one.
    :return: The world after the run.
    """
    demonstration = demonstration or IslandCornerDemonstration(
        executor_type=KinematicallySimulatedPlanExecutor
    )
    return demonstration.run()


if __name__ == "__main__":
    main()
