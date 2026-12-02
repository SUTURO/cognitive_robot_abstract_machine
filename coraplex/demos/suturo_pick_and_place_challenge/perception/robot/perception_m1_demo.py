"""
The real HSR looks at what lies in front of it and says what it sees there, such as *I
see a cup small.*

With the YOLO weights in the ``models`` folder of the perception demos, start Giskard,
then RoboKudo and the demo from this folder, with ROS 2 and the HSR workspace sourced::

    python -m robokudo.scripts.main _ae say_what_is_seen _ros_pkg perception_m1_robokudo
    python perception_m1_demo.py
"""

from __future__ import annotations

from dataclasses import dataclass

from coraplex.demonstrations import RobotDemonstration
from coraplex.perception import RoboKudoQuerying
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import PlanExecutor, RealRobotPlanExecutor
from coraplex.robot_plans.actions.core.navigation import LookAtAction
from coraplex.robot_plans.actions.core.robot_body import ParkArmsAction
from cramph.composites import Sequence
from cramph.context import ContextExtension, StatechartContext
from cramph.statechart import Statechart
from krrood_spatial_math.spatial_types import Pose
from robokudo_msgs.msg import ObjectDesignator
from semantic_digital_twin.predefined_maps.kitchen_environment import (
    KitchenEnvironment,
)
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.semantic_annotations.semantic_annotations import Sofa
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world import World

# %% the demonstration


@dataclass(kw_only=True)
class SayWhatIsSeenDemonstration(RobotDemonstration):
    """
    The HSR parks its arm, looks at the spot given by :attr:`look_target_distance` and
    :attr:`look_target_height`, and asks RoboKudo what it sees there, which RoboKudo
    says out loud through the HSR's voice; the classes it answered with are logged.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The robot of this demo: Toyota's HSR.
    """

    ros_node_name: str = "hsr_say_what_is_seen_demo"
    """
    Name of the ROS node the demo registers.
    """

    executor_type: type[PlanExecutor] = RealRobotPlanExecutor
    """
    The executor driving the real HSR, whose head camera RoboKudo sees through.
    """

    look_target_distance: float = 1.0
    """
    How far in front of the robot's base the spot it looks at lies, in meters.
    """

    look_target_height: float = 0.8
    """
    How high above the floor the spot the robot looks at lies, in meters.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(semantic_annotation_type=self.used_robot)

    def is_scene_populated(self, world: World) -> bool:
        return bool(world.get_semantic_annotations_by_type(Sofa))

    def build_context_extensions(self, world: World) -> list[ContextExtension]:
        return [
            RobotAccess(
                robot=world.get_semantic_annotations_by_type(self.used_robot)[0]
            )
        ]

    def build_statechart(self, context: StatechartContext) -> Statechart:
        hsrb = context.require_extension(extension_type=RobotAccess).robot
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    ParkArmsAction(arms=hsrb.all_arms),
                    LookAtAction(
                        look_target=Pose.from_xyz_rpy(
                            x=self.look_target_distance,
                            z=self.look_target_height,
                            reference_frame=hsrb.root,
                        )
                    ),
                ]
            )
        )
        return statechart

    def perform_plan(self, world: World) -> None:
        """Does what :meth:`RobotDemonstration.perform_plan` does, then asks
        RoboKudo for any object it sees and logs
        :meth:`describe_seen_objects`."""
        super().perform_plan(world)
        seen_objects = RoboKudoQuerying(ros_node=self.ros_node).ask(ObjectDesignator())
        self.ros_node.get_logger().info(
            self.describe_seen_objects(world=world, seen_objects=seen_objects)
        )

    def describe_seen_objects(
        self, *, world: World, seen_objects: list[ObjectDesignator]
    ) -> str:
        """
        :param world: The world the robot looked around in.
        :param seen_objects: What RoboKudo answered with.
        :return: The log line naming the classes RoboKudo answered with.
        """
        return f"RoboKudo sees: {[seen_object.type for seen_object in seen_objects]}"


# %% running it


def main(
    executor_type: type[PlanExecutor] = SayWhatIsSeenDemonstration.executor_type,
) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :return: The world the robot looked around in.
    """
    return SayWhatIsSeenDemonstration(executor_type=executor_type).run()


if __name__ == "__main__":
    main()
