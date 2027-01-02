"""
The demonstration of ``demo.py`` on the real HSR, with Giskard moving the robot, Pumas
driving its base and RoboKudo looking through its camera; see the README.
"""

from __future__ import annotations

# %% imports
from dataclasses import dataclass, field

import numpy

from coraplex.plans.plan_transformation import PlanTransformation
from coraplex.pumas_navigation import PumasNavigateAction, PumasPlanExecutor
from coraplex.robot_plans.actions.core.navigation import (
    LocalizeAction,
    PathPlanningNavigateAction,
)
from coraplex.robot_plans.actions.core.robot_body import (
    MoveManipulatorAction,
    SetGripperAction,
)
from coraplex.robot_plans.actions.core.speech import TalkAction
from cramph.monitors import CountSeconds
from cramph.world_modification_nodes import MoveBranch
from cramspeech.planning_core.plan_language import SayToken
from demo import GpsrDemonstration, LookupStepMapper, main
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.datastructures.definitions import GripperState
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from coraplex.plans.executors import PlanExecutor
    from cramph.node import StatechartNode
    from cramspeech.execution.step_mapper import StepMapper
    from cramspeech.piper import Speaker
    from krrood.entity_query_language.query.match import Match
    from robokudo.analysis_engine_process import AnalysisEngineProcess
    from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
    from semantic_digital_twin.world import World


# %% driving with Pumas
@dataclass(kw_only=True)
class PlanPathsWithPumas(PlanTransformation[PathPlanningNavigateAction]):
    """
    Has Pumas drive to the target of every path-planned drive, including those of a
    search: it plans the path itself, around the obstacles on its laser map.
    """

    def is_applicable(self, *, plan_node: PathPlanningNavigateAction) -> bool:
        return True

    def apply(self, *, plan_node: PathPlanningNavigateAction) -> None:
        drive = PumasNavigateAction(planar_goal_pose=plan_node.planar_goal_pose)
        plan_node.statechart.replace(node=plan_node, replacement=drive)


@dataclass(kw_only=True)
class PumasPathPlanExecutor(PumasPlanExecutor):
    """
    Performs plans on the real robot with Pumas driving the base everywhere:
    :attr:`plan_adaptations` is extended by :class:`PlanPathsWithPumas`.
    """

    def __post_init__(self) -> None:
        """
        Differs from :meth:`PumasPlanExecutor.__post_init__` in also adding
        :class:`PlanPathsWithPumas` to :attr:`plan_adaptations`.
        """
        self.plan_adaptations = [*self.plan_adaptations, PlanPathsWithPumas()]
        super().__post_init__()


# %% turning plan steps into actions of the HSR
@dataclass(kw_only=True)
class HSRStepMapper(LookupStepMapper):
    """
    Turns plan steps into actions of the real HSR.

    .. warning:: Giskard runs the actions in a process of its own, so it knows only
        those of CRAM, calls no function of this demonstration and keeps the answers of
        RoboKudo to itself.
    """

    searching_clearance: float = 0.25
    """
    How far the base keeps from obstacles while it searches, in meters.
    """

    standing_clearance: float = 0.3
    """
    How far the base keeps from obstacles where a drive ends, in meters.
    """

    holding_out_distance: float = 0.65
    """
    How far in front of itself the robot holds what it gives, in meters.
    """

    holding_out_height: float = 0.75
    """
    How high above the floor the robot holds what it gives, in meters.
    """

    seconds_to_take_hold: int = 5
    """
    How long the robot holds an object out after it asked the person to take it.
    """

    def create_open_search(
        self, *, item: IsGraspable
    ) -> list[StatechartNode | Match] | SayToken:
        """
        Differs from :meth:`StepMapper.create_open_search` in keeping
        :attr:`searching_clearance`.
        """
        actions = super().create_open_search(item=item)
        if isinstance(actions, SayToken):
            return actions
        *_, search = actions
        search.obstacle_clearance = self.searching_clearance
        return actions

    def create_hand_over(
        self, *, words: str
    ) -> list[StatechartNode | Match] | SayToken:
        """
        Differs from :meth:`StepMapper.create_hand_over` in holding the object out with
        the hand pointing to the person, and letting go of it after a while.

        .. warning:: The robot does not feel whether the person took hold of it.
        """
        offer = super().create_hand_over(words=words)
        if isinstance(offer, SayToken):
            return offer
        given_object = self.held_object.root
        world = self.context.world
        hand = self.arm.end_effector
        object_V_approach = world.transform(
            spatial_object=hand.approach_axis, target_frame=given_object
        )
        robot_T_object = HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=self.holding_out_distance,
            z=self.holding_out_height,
            yaw=-numpy.arctan2(float(object_V_approach.y), float(object_V_approach.x)),
            reference_frame=self.robot.root,
            child_frame=given_object,
        )
        robot_T_hand = robot_T_object @ world.compute_forward_kinematics(
            root=given_object, tip=hand.tool_frame
        )
        return [
            *offer,
            MoveManipulatorAction(arm=self.arm, goal_pose=robot_T_hand.pose),
            TalkAction(
                sentence=f"Please take it. I let go in {self.seconds_to_take_hold} "
                "seconds."
            ),
            CountSeconds(seconds=self.seconds_to_take_hold),
            SetGripperAction(
                gripper_configuration=hand.default_configuration(
                    state_type=GripperState.OPEN
                )
            ),
            MoveBranch(branch_root=given_object, new_parent=world.root),
            self.create_parking(),
        ]


# %% the demonstration
@dataclass(kw_only=True)
class RealGpsrDemonstration(GpsrDemonstration):
    """
    The real HSR carries out the same instructions as in simulation.

    The people and the objects have to be where :attr:`people` and :attr:`objects` say.
    """

    executor_type: type[PlanExecutor] = PumasPathPlanExecutor
    """
    Performs the plans on the robot, with Pumas driving its base.
    """

    mapper_type: type[StepMapper] = HSRStepMapper
    """
    Turns the steps of the plans into actions of the HSR.
    """

    map_T_scene: HomogeneousTransformationMatrix3Dimensional = field(
        default_factory=lambda: (
            HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=0.44, y=0.14, yaw=-0.058
            )
        )
    )
    """
    Where the kitchen lies in the map frame of the laser map ``apartment_master1``.
    """

    speaker: Speaker | None = None
    """
    Nobody on this computer, as the HSR says its sentences itself.
    """

    analysis_engine: AnalysisEngineProcess
    """
    Finds the people and the objects with the head camera.
    """

    def start_simulation(self, *, world: World) -> None:
        """
        Differs from :meth:`RobotDemonstration.start_simulation` in starting
        :attr:`analysis_engine` instead.
        """
        self.analysis_engine.start()

    def enter_once_the_door_is_open(self, *, world: World) -> None:
        """
        Differs from :meth:`GpsrDemonstration.enter_once_the_door_is_open` in turning a
        little left and right in the end, so that AMCL corrects where the robot is.

        .. warning:: The robot does not wait for the door, as the world its lidar reads
            holds none: open the door before the start.
        """
        super().enter_once_the_door_is_open(world=world)
        self.attempt_actions(actions=[LocalizeAction()], world=world)

    def tear_down(self) -> None:
        """
        Differs from :meth:`RobotDemonstration.tear_down` in also stopping
        :attr:`analysis_engine`.
        """
        self.analysis_engine.stop()
        super().tear_down()


# %% running it
if __name__ == "__main__":
    main(create_demonstration=RealGpsrDemonstration)
