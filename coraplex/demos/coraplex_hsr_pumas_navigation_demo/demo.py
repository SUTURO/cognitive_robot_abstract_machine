"""
The HSR drives around a corner: ahead to the corner, then, turned towards the side the
corner bends to, further on; see the README for how to run it.
"""

from __future__ import annotations

from dataclasses import dataclass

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
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world import World

# %% the demonstration


@dataclass(kw_only=True)
class CornerNavigationDemonstration(RobotDemonstration):
    """
    The HSR drives :attr:`distance_to_corner` ahead, turns by :attr:`turning_angle` and
    drives :attr:`distance_after_corner` further, both with two navigations to poses.

    The scene is empty: on the real robot, the navigation knows the walls from its own
    map.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The robot that drives around the corner.
    """

    ros_node_name: str = "hsr_pumas_navigation_demo"
    """
    The name of the ROS node the demonstration runs as.
    """

    distance_to_corner: float = 1.5
    """
    How far ahead of where the robot starts the corner lies, in meters.
    """

    turning_angle: float = np.pi / 2
    """
    How far the way turns at the corner, in radians; positive turns left.
    """

    distance_after_corner: float = 1.5
    """
    How far past the corner the robot drives, in meters.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification()

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(semantic_annotation_type=self.used_robot)

    @called_positionally
    def is_scene_populated(self, world: World) -> bool:
        """
        :return: Always True, since the scene holds nothing to add.
        """
        return True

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
        Drive to the corner, then past it, from where the robot stands when the plan is
        built.
        """
        robot = context.require_extension(extension_type=RobotAccess).robot
        world_T_start = robot.root.global_pose.homogeneous_matrix
        world_T_corner = world_T_start @ HomogeneousTransformationMatrix.from_xyz_rpy(
            x=self.distance_to_corner, yaw=self.turning_angle
        )
        world_T_goal = world_T_corner @ HomogeneousTransformationMatrix.from_xyz_rpy(
            x=self.distance_after_corner
        )
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    NavigateAction(
                        planar_goal_pose=Pose2D.from_pose(world_T_corner.pose)
                    ),
                    NavigateAction(
                        planar_goal_pose=Pose2D.from_pose(world_T_goal.pose)
                    ),
                ]
            )
        )
        return statechart


# %% running it


def main(demonstration: CornerNavigationDemonstration | None = None) -> World:
    """
    Run the demonstration.

    :param demonstration: The demonstration to run, by default a kinematically simulated
        one.
    :return: The world after the run.
    """
    demonstration = demonstration or CornerNavigationDemonstration(
        executor_type=KinematicallySimulatedPlanExecutor
    )
    return demonstration.run()


if __name__ == "__main__":
    main()
