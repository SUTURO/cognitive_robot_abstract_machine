"""
The HSR drives to the living room and then to the kitchen of the kitchen environment, in
MuJoCo.

Run it from this folder::

    python demo_in_kitchen.py
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import timedelta
from enum import StrEnum

from typing_extensions import TYPE_CHECKING

from coraplex.demonstrations import RobotDemonstration
from coraplex.exceptions import GoalOutsideEveryRoom
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import ForwardDrivingPlanExecutor
from coraplex.robot_plans.actions.core.navigation import (
    DrivesBase,
    PathPlanningNavigateAction,
)
from coraplex.robot_plans.actions.core.robot_body import ParkArmsAction
from cramph.composites import Parallel, Sequence
from cramph.statechart import Statechart
from giskardpy.motion_statechart.tasks.joint_tasks import JointPositionList
from krrood_image.color import NamedColor
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.joint_state import JointState
from semantic_digital_twin.predefined_maps.kitchen_environment import KitchenEnvironment
from semantic_digital_twin.robots.hsrb import HSRB, HSRBJoint
from semantic_digital_twin.reasoning.queries import find_free_standing_pose
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Floor,
    Kitchen,
    LivingRoom,
    TrashCan,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world_description.geometry import Scale

if TYPE_CHECKING:
    from coraplex.plans.executors import PlanExecutor
    from cramph.context import ContextExtension, StatechartContext
    from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
    from semantic_digital_twin.robots.robot_parts import AbstractRobot
    from semantic_digital_twin.world import World
    from semantic_digital_twin.world_description.world_entity import SemanticAnnotation


# %% the scene


class AddedTrashCan(StrEnum):
    """
    The trash cans this demonstration adds to the kitchen environment as obstacles.
    """

    KITCHEN = "middle_trash_can"
    """
    Stands in the middle of the kitchen.
    """

    LIVING_ROOM = "trash_can_living_room"
    """
    Stands in the middle of the living room.
    """


# %% the demonstration


@dataclass(kw_only=True)
class KitchenNavigationDemonstration(RobotDemonstration):
    """
    The HSR parks its arm, turns its head to the front of its base and drives from
    :attr:`robot_start` to the free floor nearest :attr:`first_goal_type`, then to the
    free floor nearest :attr:`second_goal_type`, each time facing the goal.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The robot that drives.
    """

    ros_node_name: str = "hsr_kitchen_navigation_demo"
    """
    Name of the node this demonstration registers.
    """

    executor_type: type[PlanExecutor] = ForwardDrivingPlanExecutor
    """
    The executor running the plan, which performs it in MuJoCo.
    """

    collision_avoidance: bool = True
    """
    Whether collision avoidance is added to every motion state chart of this run.
    """

    simulation_time_per_action: timedelta | None = timedelta(seconds=120)
    """
    The simulated time each action may take, enough for a drive that crosses the
    apartment around the furniture.
    """

    event_segmentation: bool = False
    """
    Whether the events of this run are segmented; there is nothing to segment here.
    """

    robot_start: HomogeneousTransformationMatrix3Dimensional = field(
        default_factory=lambda: (
            HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(x=0, y=0)
        )
    )
    """
    Where the HSR stands before the plan begins.
    """

    first_goal_type: type[SemanticAnnotation] = LivingRoom
    """
    The type of the annotation the HSR drives to first.
    """

    second_goal_type: type[SemanticAnnotation] = Kitchen
    """
    The type of the annotation the HSR drives to after the first goal.
    """

    obstacle_clearance: float = 0.1
    """
    How much further than its base radius the HSR keeps away from furniture, in meters,
    so that its parked hand passes the furniture too.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(
            semantic_annotation_type=self.used_robot,
            odometry_T_robot_start=self.robot_start,
        )

    def is_scene_populated(self, *, world: World) -> bool:
        return world.is_kinematic_structure_entity_in_world_by_name(name="sofa")

    def populate_scene(self, *, world: World) -> None:
        """
        Unlike :meth:`RobotDemonstration.populate_scene`, stands every
        :class:`AddedTrashCan` on the floor, for the HSR to drive around.
        """
        root_T_trash_cans = {
            AddedTrashCan.KITCHEN: HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=2.317, y=-0.843, z=0.2
            ),
            AddedTrashCan.LIVING_ROOM: HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=2.317, y=2.2245, z=0.2
            ),
        }
        with world.modify_world():
            for name, root_T_trash_can in root_T_trash_cans.items():
                trash_can = TrashCan.get_annotation_specification(
                    name=name,
                    root_specification=TrashCan.get_default_root_kinematic_structure_entity_specification(
                        scale=Scale(x=0.30, y=0.30, z=0.40), wall_thickness=0.02
                    ),
                ).spawn(world=world, parent_T_self=root_T_trash_can)
                for shape in trash_can.root.visual.shapes:
                    shape.color = NamedColor.GRAY.color

    def acquire_world(self) -> World:
        """
        Obtain the world as :meth:`RobotDemonstration.acquire_world` does, in which the
        whole HSR may touch the kitchen's floors.
        """
        world = super().acquire_world()
        [robot] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.used_robot
        )
        with world.modify_world():
            world.collision_manager.add_ignore_collision_rule(
                rule=AllowCollisionBetweenGroups(
                    body_group_a=robot.bodies_with_collision,
                    body_group_b=[
                        floor.root
                        for floor in world.get_semantic_annotations_by_type(
                            semantic_annotation_type=Floor
                        )
                    ],
                )
            )
        return world

    def build_context_extensions(self, *, world: World) -> list[ContextExtension]:
        return [
            RobotAccess(
                robot=world.get_semantic_annotations_by_type(
                    semantic_annotation_type=self.used_robot
                )[0]
            )
        ]

    def plan_goal_poses(self, *, robot: AbstractRobot) -> list[Pose2Dimensional]:
        """
        :param robot: The robot that drives, standing where the drive begins.
        :return: Where the robot is to stand at each goal, in the order it drives there.
        :raises GoalOutsideEveryRoom: If a goal lies over no room's floor.
        """
        goal_poses = []
        start = None
        for goal_type in (self.first_goal_type, self.second_goal_type):
            [goal] = robot._world.get_semantic_annotations_by_type(
                semantic_annotation_type=goal_type
            )
            goal_pose = find_free_standing_pose(robot=robot, goal=goal, start=start)
            if goal_pose is None:
                raise GoalOutsideEveryRoom(goal=goal)
            goal_poses.append(goal_pose)
            start = goal_pose.position
        return goal_poses

    def build_statechart(self, *, context: StatechartContext) -> Statechart:
        robot = context.require_extension(extension_type=RobotAccess).robot
        [first_goal, second_goal] = self.plan_goal_poses(robot=robot)
        head_forward = JointState(
            connections=[context.world.get_connection_by_name(name=HSRBJoint.HEAD_PAN)],
            target_values=[0.0],
        )
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    Parallel(
                        nodes=[
                            ParkArmsAction(arms=robot.all_arms),
                            JointPositionList(goal_state=head_forward),
                        ]
                    ),
                    PathPlanningNavigateAction(
                        planar_goal_pose=first_goal,
                        obstacle_clearance=self.obstacle_clearance,
                    ),
                    PathPlanningNavigateAction(
                        start=first_goal,
                        obstacle_clearance=self.obstacle_clearance,
                        planar_goal_pose=second_goal,
                    ),
                ]
            )
        )
        return statechart


def main(headless: bool = False) -> World:
    """
    Run the demonstration.

    :param headless: Whether the physics runs without a viewer.
    :return: The world the HSR drove in.
    """
    return KitchenNavigationDemonstration(headless=headless).run()


if __name__ == "__main__":
    main()
