"""
Driving a real robot's base with the Pumas navigation of the lab, which plans its path
on the laser map: as an action that turns the base once Pumas arrived, and as the plan
transformation that has Pumas drive wherever a plan navigates.

.. note:: Importing this module needs ``geometry_msgs``, ``std_msgs`` and ``rclpy``.
"""

from __future__ import annotations

from dataclasses import dataclass


from coraplex.plans.executors import RealRobotPlanExecutor
from coraplex.plans.plan_transformation import PlanTransformation
from coraplex.robot_plans.actions.base import SequentialAction
from coraplex.robot_plans.actions.core.navigation import NavigateAction
from coraplex.robot_plans.mixins import HasPlanarGoalPoseParameter
from cramph.node import StatechartNode
from giskardpy.motion_statechart.ros2_nodes.pumas_navigation import PumasNavigation
from giskardpy.motion_statechart.tasks.cartesian_tasks import CartesianOrientation
from semantic_digital_twin.world_description.kinematic_chain import KinematicChain

# %% the Pumas action


@dataclass(eq=False, repr=False, kw_only=True)
class PumasNavigateAction(SequentialAction, HasPlanarGoalPoseParameter):
    """
    Has the Pumas navigation of the lab drive the robot's base to the position of
    :attr:`planar_goal_pose`, around the obstacles on its laser map, and then has
    Giskard turn the base on the spot until it faces the way :attr:`planar_goal_pose`
    does.
    """

    def create_steps(self) -> list[StatechartNode]:
        goal = self.robot.mobile_base.pose_facing(heading=self.planar_goal_pose)
        return [
            PumasNavigation(goal_position=goal.position, drive=self.robot.drive),
            CartesianOrientation(
                kinematic_chain=KinematicChain(
                    root=self.world.root, tip=self.robot.drive.child
                ),
                goal_orientation=goal.rotation_matrix,
            ),
        ]


# %% navigating with Pumas


@dataclass(kw_only=True)
class NavigateWithPumas(PlanTransformation[NavigateAction]):
    """
    Puts a :class:`PumasNavigateAction` to the same pose in the place of every
    :class:`~coraplex.robot_plans.actions.core.navigation.NavigateAction` of a plan, so
    that Pumas drives the base instead of Giskard.

    The arrival tolerance of the navigation is given up for the
    :attr:`~PumasNavigation.position_threshold` of :class:`PumasNavigation` and the
    threshold of the turn on the spot.
    """

    def is_applicable(self, *, plan_node: NavigateAction) -> bool:
        return True

    def apply(self, *, plan_node: NavigateAction) -> None:
        plan_node.statechart.replace(
            node=plan_node,
            replacement=PumasNavigateAction(
                planar_goal_pose=plan_node.planar_goal_pose
            ),
        )


@dataclass(kw_only=True)
class PumasPlanExecutor(RealRobotPlanExecutor):
    """
    Performs plans on the real robot with Pumas driving the base:
    :attr:`plan_adaptations` is extended by :class:`NavigateWithPumas`.
    """

    def __post_init__(self) -> None:
        """
        Add :class:`NavigateWithPumas` to :attr:`plan_adaptations` before the executor
        is set up.
        """
        self.plan_adaptations = [*self.plan_adaptations, NavigateWithPumas()]
        super().__post_init__()
