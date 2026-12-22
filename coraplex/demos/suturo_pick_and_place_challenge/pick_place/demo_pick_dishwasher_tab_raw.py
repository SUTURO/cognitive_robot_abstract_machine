"""
The HSR, standing before the coffee table, takes a tab that exists only in the world
model from the table corner nearest to it and parks its arm with it. It neither drives
nor perceives.

Run it from this folder, in MuJoCo, without physics or on the real HSR::

    python demo_pick_dishwasher_tab_raw.py --execution mujoco
    python demo_pick_dishwasher_tab_raw.py --execution kinematic
    python demo_pick_dishwasher_tab_raw.py --execution real --talking
"""

# ruff: noqa: E402
from __future__ import annotations

# %% finding the modules of this folder and of the suturo challenge

import sys
from pathlib import Path

# Started from anywhere or imported by Giskard, the demonstration imports itself, the
# exceptions of this folder and the perception of the suturo challenge by bare names.
sys.path[:0] = [
    folder
    for folder in map(
        str, [Path(__file__).resolve().parent, Path(__file__).resolve().parents[1]]
    )
    if folder not in sys.path
]

# %% imports

import argparse
import time
from dataclasses import dataclass, field
from datetime import timedelta
from enum import StrEnum

import mujoco
import numpy as np
from typing_extensions import TYPE_CHECKING, Self

from coraplex.datastructures.trajectory import PoseTrajectory
from coraplex.demonstrations import RobotDemonstration
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import (
    KinematicallySimulatedPlanExecutor,
    PhysicallySimulatedPlanExecutor,
    PlanExecutor,
    RealRobotPlanExecutor,
)
from coraplex.querying.grasp_closeness import GraspsByCloseness
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from coraplex.robot_plans.actions.core.robot_body import (
    FollowToolCenterPointPathAction,
    MoveTorsoAction,
    ParkArmsAction,
)
from coraplex.robot_plans.actions.core.speech import TalkAction
from cramph.composites import Sequence
from cramph.statechart import Statechart
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Pose3Dimensional,
)
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from semantic_digital_twin.adapters.multi_sim import MujocoSim
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
    AllowCollisionRule,
)
from semantic_digital_twin.datastructures.definitions import GripperState, TorsoState
from semantic_digital_twin.datastructures.joint_state import JointState
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.predefined_maps.kitchen_environment import (
    KitchenEnvironment,
)
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    DishwasherTab,
    Floor,
)
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world_description.contact import ContactParameters

from exceptions import PerceptionNotSupported
from perception.robokudo_pipeline.textured_objects import TexturedObject

if TYPE_CHECKING:
    from cramph.context import ContextExtension, StatechartContext
    from cramph.node import StatechartNode
    from semantic_digital_twin.collision_checking.collision_matrix import CollisionRule
    from semantic_digital_twin.robots.robot_parts import AbstractRobot, EndEffector
    from semantic_digital_twin.world import World
    from semantic_digital_twin.world_description.world_entity import Body

# %% how a demonstration runs


class ExecutionMode(StrEnum):
    """
    What performs the plan of a demonstration.
    """

    PHYSICS_SIMULATION = "mujoco"
    """
    The simulated HSR, with the physics of MuJoCo.
    """

    KINEMATIC_SIMULATION = "kinematic"
    """
    The simulated HSR without physics: MuJoCo is off.
    """

    REAL_ROBOT = "real"
    """
    The real HSR, driven through a running Giskard.
    """

    @property
    def executor_type(self) -> type[PlanExecutor]:
        """
        The executor that performs a plan this way.
        """
        if self is ExecutionMode.PHYSICS_SIMULATION:
            return PhysicallySimulatedPlanExecutor
        if self is ExecutionMode.KINEMATIC_SIMULATION:
            return KinematicallySimulatedPlanExecutor
        return RealRobotPlanExecutor


@dataclass(kw_only=True)
class RunParameters:
    """
    How to run the demonstration.
    """

    execution: ExecutionMode = ExecutionMode.PHYSICS_SIMULATION
    """
    What performs the plan.
    """

    talking: bool = False
    """
    Whether the robot says what it is about to do.
    """

    perception: bool = False
    """
    Whether the robot looks for the object it takes.
    """

    headless: bool = False
    """
    Whether MuJoCo runs without a window.
    """

    collision_avoidance: bool = True
    """
    Whether the motions avoid collisions.
    """

    scene_joints_movable: bool = False
    """
    Whether the joints of the kitchen's furniture can move.
    """

    @classmethod
    def from_command_line(cls) -> Self:
        """
        :return: The parameters the command line of this process states.
        """
        parser = argparse.ArgumentParser()
        parser.add_argument(
            "--execution",
            type=ExecutionMode,
            choices=list(ExecutionMode),
            default=ExecutionMode.PHYSICS_SIMULATION,
        )
        parser.add_argument("--talking", action="store_true")
        parser.add_argument("--perception", action="store_true")
        parser.add_argument("--headless", action="store_true")
        parser.add_argument(
            "--no-collision-avoidance",
            dest="collision_avoidance",
            action="store_false",
        )
        parser.add_argument("--scene-joints-movable", action="store_true")
        return cls(**vars(parser.parse_args()))


# %% geometry


@dataclass(kw_only=True)
class SpotOnSurface:
    """
    A spot on the top of a horizontal surface where an object stands upright, in the
    frame of the surface's body.
    """

    x: float
    """
    Where the object stands along the x axis of the surface's body, in meters.
    """

    y: float
    """
    Where the object stands along the y axis of the surface's body, in meters.
    """

    yaw: float = 0.0
    """
    Which way the object faces, about the z axis of the surface's body.
    """

    def compute_resting_pose(self, *, surface: Body, body: Body) -> Pose3Dimensional:
        """
        :param surface: The body whose top the object stands on.
        :param body: The body of the object.
        :return: The pose of ``body`` in the frame of ``surface`` at which its lowest
            point rests on the top of ``surface``.
        """
        surface_box = surface.collision.bounding_box_collection_in_frame(
            reference_frame=surface
        ).bounding_box()
        body_box = body.collision.bounding_box_collection_in_frame(
            reference_frame=body
        ).bounding_box()
        return Pose3Dimensional.from_xyz_rpy(
            x=self.x,
            y=self.y,
            z=surface_box.max_z - body_box.min_z,
            yaw=self.yaw,
            reference_frame=surface,
        )


# %% picking up


@dataclass(kw_only=True)
class AllowCollisionWithPickedObject(AllowCollisionRule):
    """
    Removes all collision checks that include the object being picked up, so the wrist
    may come close to an object deeper than the fingers reach into it.
    """

    graspable: IsGraspable
    """
    The object being picked up.
    """

    def _update(self, *, world: World) -> None:
        self.allowed_collision_bodies = {self.graspable.root}


@dataclass(eq=False, repr=False, kw_only=True)
class BaseHoldingPickUpAction(PickUpAction):
    """
    A :class:`PickUpAction` that lets the robot touch the object it picks up.
    """

    def create_temporary_collision_rules(self) -> list[CollisionRule]:
        """
        :return: The allowances of a pick-up, and one for the robot to touch the picked
            object.
        """
        return [
            *super().create_temporary_collision_rules(),
            AllowCollisionWithPickedObject(graspable=self.grasp_candidate.graspable),
        ]


# %% the bodies


class RawDemoBody(StrEnum):
    """
    The names of the bodies the demonstration works with.
    """

    DISHWASHER_TAB = "dishwasher_tab"
    COFFEE_TABLE = "coffee_table"


class TabAnnouncement(StrEnum):
    """
    What the HSR says about the dishwasher tab.
    """

    PICKING_UP = "I will pick up the dishwasher tab."


# %% the demonstration


@dataclass(kw_only=True)
class DishwasherTabRawDemonstration(RobotDemonstration):
    """
    The HSR takes the tab diagonally from above off the coffee table corner nearest to
    it, with the fingertips rather than the palm, and parks its arm with it.
    """

    ros_node_name: str = "hsr_dishwasher_tab_raw_demo"
    """
    Name of the node this demonstration registers.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The robot that takes the tab.
    """

    executor_type: type[PlanExecutor] = PhysicallySimulatedPlanExecutor
    """
    The executor running the plan, which by default performs it in MuJoCo.
    """

    collision_avoidance: bool = True
    """
    Whether collision avoidance is added to every motion state chart of this run.
    """

    scene_joints_movable: bool = False
    """
    Whether the joints of the scene can move, see
    :attr:`~coraplex.demonstrations.RobotDemonstration.scene_joints_movable`.
    """

    talking: bool = False
    """
    Whether the robot says what it is about to do.
    """

    perception: bool = False
    """
    Whether the robot looks for the object it takes.
    """

    grasp_position_threshold: float = 0.02
    """
    How close the hand comes to the grasp before the gripper closes, in meters.
    """

    friction_cone: mujoco.mjtCone = mujoco.mjtCone.mjCONE_ELLIPTIC
    """
    The friction cone of the contacts, the elliptic one keeping a held object from
    creeping.
    """

    impedance_ratio: float = 2.0
    """
    How much harder sliding is than pressing in.
    """

    no_slip_iterations: int = 10
    """
    Passes spent removing the slip soft contacts leave, so the held tab stays where the
    fingertips hold it.
    """

    keep_viewer_open: bool = False
    """
    Whether the MuJoCo window stays open, with the physics running, until it is closed
    by hand.
    """

    viewer_refresh_period: timedelta = timedelta(milliseconds=20)
    """
    How much the physics advances between two refreshes of a window left open.
    """

    robot_start: HomogeneousTransformationMatrix3Dimensional = field(
        default_factory=lambda: (
            HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(x=3.7, y=2.5)
        )
    )
    """
    Where the simulated HSR stands, before the coffee table and facing it; the real
    robot stays where it is.
    """

    corner_inset: float = 0.08
    """
    How far from both edges of the table corner the tab lies, in meters.
    """

    approach_clearance: float = 0.1
    """
    How far back along the approach the gripper starts its final approach, in meters:

    far enough to be reached while keeping clear of the table.
    """

    gripper_clearance: float = 0.003
    """
    How far above the table the closed gripper stays at the grasp, in meters.
    """

    holding_joint_velocity: float = 0.3
    """
    The highest speed of each arm joint, in rad/s, while the arm parks with the tab in
    the hand, which holds it only at the fingertips.
    """

    closing_search_steps: int = 20
    """
    How many halvings find the gripper state whose fingers touch the tab.
    """

    closing_sweep_steps: int = 15
    """
    How many gripper states between open and touching the tab are checked for how low
    the fingers reach.
    """

    grip_contact_time_constant: timedelta = timedelta(milliseconds=4)
    """
    How long a contact of the tab or a fingertip takes to resolve a penetration in
    simulation; shorter keeps the fingers further out of the tab.
    """

    fingertip_friction: float = 1.0
    """
    The sliding friction coefficient of the simulated fingertips.
    """

    @classmethod
    def from_parameters(cls, *, parameters: RunParameters) -> Self:
        """
        :param parameters: How the demonstration runs.
        :return: The demonstration running that way.
        """
        return cls(
            executor_type=parameters.execution.executor_type,
            talking=parameters.talking,
            perception=parameters.perception,
            headless=parameters.headless,
            collision_avoidance=parameters.collision_avoidance,
            scene_joints_movable=parameters.scene_joints_movable,
        )

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(
            semantic_annotation_type=self.used_robot,
            odometry_T_robot_start=self.robot_start,
        )

    def acquire_world(self) -> World:
        """
        Obtain the world as :meth:`RobotDemonstration.acquire_world` does, in which the
        HSR may touch the kitchen's floors.
        """
        world = super().acquire_world()
        self.allow_touching(
            world=world,
            bodies=[
                floor.root
                for floor in world.get_semantic_annotations_by_type(
                    semantic_annotation_type=Floor
                )
            ],
        )
        return world

    def build_simulation(self, *, world: World) -> MujocoSim:
        """
        :param world: The world to simulate.
        :return: The simulation of ``world``, with the friction cone and the solver
            settings of this demonstration.
        """
        return MujocoSim(
            world=world,
            headless=self.headless,
            cone=self.friction_cone,
            impratio=self.impedance_ratio,
            noslip_iterations=self.no_slip_iterations,
        )

    def build_context_extensions(self, *, world: World) -> list[ContextExtension]:
        [robot] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.used_robot
        )
        return [RobotAccess(robot=robot)]

    def tear_down(self) -> None:
        """
        Waits for the window to be closed if :attr:`keep_viewer_open`, then does what
        :meth:`RobotDemonstration.tear_down` does.
        """
        if self.keep_viewer_open and self.simulation is not None and not self.headless:
            while self.simulation.simulator.renderer.is_running():
                self.simulation.step_simulation(duration=self.viewer_refresh_period)
                time.sleep(self.viewer_refresh_period.total_seconds())
        super().tear_down()

    # %% objects

    def allow_touching(self, *, world: World, bodies: list[Body]) -> None:
        """
        :param world: The world the plan is performed in.
        :param bodies: What collision avoidance then ignores for the whole robot.
        """
        [robot] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.used_robot
        )
        with world.modify_world():
            world.collision_manager.add_ignore_collision_rule(
                rule=AllowCollisionBetweenGroups(
                    body_group_a=robot.bodies_with_collision, body_group_b=bodies
                )
            )

    def spawn_graspable(
        self,
        *,
        world: World,
        annotation_type: type[IsGraspable],
        name: str,
        mesh_file: Path,
    ) -> IsGraspable:
        """
        :return: The object, spawned from its mesh, free to move and with the contacts a
            gripper holds it by.
        """
        graspable = annotation_type.get_annotation_specification(
            name=name,
            root_specification=BodySpecification.mesh(
                name=name,
                filename=str(mesh_file),
                connection_specification=Connection6DoFSpecification(),
            ),
        ).spawn(world=world)
        ContactParameters.create_for_grasped_object().apply_to(
            bodies=graspable.bodies_with_collision
        )
        return graspable

    # %% the plan

    def create_saying_steps(self, *, sentence: str) -> list[StatechartNode]:
        """
        :param sentence: What the robot says, in English.
        :return: The steps saying ``sentence``, none if :attr:`talking` is off.
        """
        if not self.talking:
            return []
        return [TalkAction(sentence=sentence)]

    def is_scene_populated(self, *, world: World) -> bool:
        return world.is_kinematic_structure_entity_in_world_by_name(
            name=RawDemoBody.COFFEE_TABLE.value
        )

    def populate_scene(self, *, world: World) -> None:
        """
        Adds nothing: the tab is laid on the table once the robot's position is known,
        see :meth:`start_simulation`.
        """

    def start_simulation(self, *, world: World) -> None:
        """
        Lays the tab on the coffee table and stiffens the contacts of the grasp first,
        so the physics starts with both, then does what
        :meth:`RobotDemonstration.start_simulation` does.
        """
        if self.perception:
            raise PerceptionNotSupported(demonstration_type=type(self))
        tab = self.lay_tab_on_table(world=world)
        self.stiffen_grasp_contacts(tab=tab)
        super().start_simulation(world=world)

    def build_statechart(self, *, context: StatechartContext) -> Statechart:
        """
        Park the arm, raise the torso, take the tab, park the arm with it and lower the
        torso.
        """
        world = context.world
        tab = world.get_semantic_annotation_by_name(
            name=RawDemoBody.DISHWASHER_TAB.value
        )
        [robot] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.used_robot
        )
        [arm] = robot.all_arms
        grasp = self._compute_grasp(
            standing_pose=Pose2Dimensional.from_pose(pose=robot.root.global_pose),
            graspable=tab,
        )
        pick_up = BaseHoldingPickUpAction(
            grasp_candidate=grasp,
            arm=arm,
            position_threshold=self.grasp_position_threshold,
            approach_clearance=self.approach_clearance,
        )
        pre_grasp_pose = pick_up.grasp_pose_sequence(
            reference_T_grasp=grasp.grasp_pose,
            end_effector=arm.end_effector,
            grasp_candidate=grasp,
        ).pre_grasp
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    ParkArmsAction(arms=[arm]),
                    MoveTorsoAction(torso_state=TorsoState.HIGH),
                    # The pick-up lets the gripper touch anything, so it starts only
                    # once the gripper is already before the grasp.
                    FollowToolCenterPointPathAction(
                        arm=arm,
                        target_locations=PoseTrajectory(
                            poses=[
                                world.transform(
                                    spatial_object=pre_grasp_pose,
                                    target_frame=world.root,
                                )
                            ]
                        ),
                    ),
                    *self.create_saying_steps(
                        sentence=TabAnnouncement.PICKING_UP.value
                    ),
                    pick_up,
                    ParkArmsAction(
                        arms=[arm], max_joint_velocity=self.holding_joint_velocity
                    ),
                    MoveTorsoAction(torso_state=TorsoState.LOW),
                ]
            )
        )
        return statechart

    def _compute_grasp(
        self, *, standing_pose: Pose2Dimensional, graspable: IsGraspable
    ) -> GraspCandidate:
        """
        :param standing_pose: Where the robot stands to take ``graspable``.
        :param graspable: An object lying flat.
        :return: The diagonal grasp of ``graspable`` closest to the robot standing
            there, turned about its approach axis the way the hand reaches with the
            smaller turn of its wrist, lowered until no point of the gripper comes closer
            than :attr:`gripper_clearance` to the bottom of ``graspable`` while the
            fingers close from open until they touch it.
        """
        world = graspable.root._world
        [robot] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.used_robot
        )
        [arm] = robot.all_arms
        [closest] = GraspsByCloseness(
            graspable=graspable, standing_position=standing_pose, number_of_grasps=1
        )()
        grasp_pose = min(
            (
                closest.grasp_pose,
                (
                    closest.grasp_pose.to_coordinate_change()
                    @ HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                        roll=np.pi
                    )
                ).pose,
            ),
            key=lambda pose: self._compute_wrist_turn(
                grasp_pose=pose, standing_pose=standing_pose, robot=robot
            ),
        )
        bottom_height = (
            graspable.root.collision.bounding_box_collection_in_frame(
                reference_frame=graspable.root
            )
            .bounding_box()
            .min_z
        )
        sweep = self.compute_closing_sweep(
            end_effector=arm.end_effector, grasp_pose=grasp_pose, graspable=graspable
        )
        gripper_gap = (
            min(
                self.compute_lowest_height(
                    end_effector=arm.end_effector,
                    grasp_pose=grasp_pose,
                    joint_state=joint_state,
                )
                for joint_state in sweep
            )
            - bottom_height
        )
        grasp_pose.z = grasp_pose.z + self.gripper_clearance - gripper_gap
        return GraspCandidate(graspable=graspable, grasp_pose=grasp_pose)

    def compute_closing_sweep(
        self,
        *,
        end_effector: EndEffector,
        grasp_pose: Pose3Dimensional,
        graspable: IsGraspable,
    ) -> list[JointState]:
        """
        :param end_effector: The gripper.
        :param grasp_pose: The grasp, in the frame of ``graspable``.
        :param graspable: The object the gripper closes on.
        :return: :attr:`closing_sweep_steps` states from the open gripper to the one
            whose fingers stand as far apart as ``graspable`` is wide along the closing
            axis at ``grasp_pose``, where the fingers first touch it.
        """
        world = end_effector._world
        opened = end_effector.get_joint_state_by_type(state_type=GripperState.OPEN)
        closed = end_effector.get_joint_state_by_type(state_type=GripperState.CLOSE)
        object_T_tool = end_effector.tool_frame_goal_for_grasp(
            grasp_pose=grasp_pose
        ).to_np()
        closing_direction = (
            object_T_tool[:3, :3] @ end_effector.closing_axis.to_np()[:3]
        )
        object_width = float(
            np.ptp(graspable.root.collision.combined_mesh.vertices @ closing_direction)
        )

        with world.reset_state_context():
            low, high = 0.0, 1.0
            for _ in range(self.closing_search_steps):
                middle = (low + high) / 2
                if (
                    end_effector.separation_at(
                        joint_state=self.interpolate_gripper_state(
                            opened=opened, closed=closed, fraction=middle
                        )
                    )
                    > object_width
                ):
                    low = middle
                else:
                    high = middle
        return [
            self.interpolate_gripper_state(
                opened=opened, closed=closed, fraction=fraction
            )
            for fraction in np.linspace(0.0, low, self.closing_sweep_steps)
        ]

    @staticmethod
    def interpolate_gripper_state(
        *, opened: JointState, closed: JointState, fraction: float
    ) -> JointState:
        """
        :param opened: The state of the open gripper.
        :param closed: The state of the closed gripper, over the same connections.
        :param fraction: How far from ``opened`` towards ``closed``, from 0 to 1.
        :return: The state that far between the two.
        """
        return JointState(
            connections=opened.connections,
            target_values=[
                open_value
                + fraction * (closed.target_value(connection=connection) - open_value)
                for connection, open_value in opened.items()
            ],
        )

    @staticmethod
    def compute_lowest_height(
        *,
        end_effector: EndEffector,
        grasp_pose: Pose3Dimensional,
        joint_state: JointState,
    ) -> float:
        """
        :param end_effector: The gripper.
        :param grasp_pose: A grasp frame the gripper is brought to.
        :param joint_state: The state of the gripper's fingers.
        :return: How high the gripper's lowest point stands at ``grasp_pose`` in
            ``joint_state``, along the z-axis of the frame ``grasp_pose`` is expressed
            in, in meters.
        """
        world = end_effector._world
        reference_T_tool = end_effector.tool_frame_goal_for_grasp(
            grasp_pose=grasp_pose
        ).to_np()
        with world.reset_state_context():
            joint_state.apply_to(world=world)
            lowest_heights = []
            for body in end_effector.bodies_with_collision:
                mesh = body.collision.combined_mesh.copy()
                mesh.apply_transform(
                    reference_T_tool
                    @ world.compute_forward_kinematics_np(
                        root=end_effector.tool_frame, tip=body
                    )
                )
                lowest_heights.append(float(mesh.bounds[0][2]))
        return min(lowest_heights)

    def _compute_wrist_turn(
        self,
        *,
        grasp_pose: Pose3Dimensional,
        standing_pose: Pose2Dimensional,
        robot: AbstractRobot,
    ) -> float:
        """
        :param grasp_pose: A grasp, in the frame of the object it is on.
        :param standing_pose: Where the robot stands while it takes the grasp.
        :param robot: The robot, with a single arm.
        :return: The angle, in radians, by which the robot's tool frame turns relative
            to the robot's base from how it stands now to how ``grasp_pose`` needs it,
            with the robot standing at ``standing_pose``.
        """
        world = robot._world
        [arm] = robot.all_arms
        gripper = arm.end_effector
        base_R_tool_now = world.compute_forward_kinematics_np(
            root=robot.root, tip=gripper.tool_frame
        )[:3, :3]
        world_T_standing = world.transform(
            spatial_object=standing_pose.pose, target_frame=world.root
        ).to_np()
        world_T_tool_goal = world.transform(
            spatial_object=gripper.tool_frame_goal_for_grasp(grasp_pose=grasp_pose),
            target_frame=world.root,
        ).to_np()
        base_R_tool_goal = (np.linalg.inv(world_T_standing) @ world_T_tool_goal)[:3, :3]
        cosine = (np.trace(base_R_tool_now.T @ base_R_tool_goal) - 1.0) / 2.0
        return float(np.arccos(np.clip(cosine, -1.0, 1.0)))

    def lay_tab_on_table(self, *, world: World) -> DishwasherTab:
        """
        :param world: The world the plan is performed in.
        :return: The tab, lying :attr:`corner_inset` inside the corner of the coffee
            table nearest to the robot, which the whole robot may touch; a tab left by
            an earlier run is moved there.
        """
        table = world.get_semantic_annotation_by_name(
            name=RawDemoBody.COFFEE_TABLE.value
        ).root
        name = RawDemoBody.DISHWASHER_TAB.value
        if world.is_kinematic_structure_entity_in_world_by_name(name=name):
            tab = world.get_semantic_annotation_by_name(name=name)
            # A tab an earlier run picked up still hangs from the hand, where Giskard
            # counts it as part of the robot and aborts on it touching the table.
            with world.modify_world():
                world.move_branch(branch_root=tab.root, new_parent=world.root)
        else:
            tab = self.spawn_graspable(
                world=world,
                annotation_type=DishwasherTab,
                name=name,
                mesh_file=TexturedObject.DISHWASHERTAB.untextured_mesh_file,
            )
            # Also while the fingers hold it.
            self.allow_touching(world=world, bodies=tab.bodies_with_collision)
        tab.root.parent_connection.origin = world.transform(
            spatial_object=self.compute_corner_pose(table=table, tab=tab),
            target_frame=world.root,
        ).to_coordinate_change()
        return tab

    def stiffen_grasp_contacts(self, *, tab: DishwasherTab) -> None:
        """
        :param tab: The tab, which gets the contacts a gripper holds it by, as do the
            robot's fingertips, since physics blends the two sides of a contact.
        """
        ContactParameters.create_for_grasped_object(
            resolution_time_constant=self.grip_contact_time_constant
        ).apply_to(bodies=tab.bodies_with_collision)
        world = tab.root._world
        [robot] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.used_robot
        )
        [arm] = robot.all_arms
        ContactParameters.create_for_grasped_object(
            sliding_friction=self.fingertip_friction,
            resolution_time_constant=self.grip_contact_time_constant,
        ).apply_to(bodies=[finger.tip for finger in arm.end_effector.fingers])

    def compute_corner_pose(
        self, *, table: Body, tab: DishwasherTab
    ) -> Pose3Dimensional:
        """
        :param table: The body of the coffee table.
        :param tab: The tab.
        :return: The pose, in the frame of ``table``, at which the tab rests on the
            table :attr:`corner_inset` inside the corner nearest to the robot.
        """
        world = table._world
        [robot] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.used_robot
        )
        table_box = table.collision.bounding_box_collection_in_frame(
            reference_frame=table
        ).bounding_box()
        robot_position = world.transform(
            spatial_object=robot.root.global_pose, target_frame=table
        ).position.to_np()
        spot = SpotOnSurface(
            x=float(np.sign(robot_position[0]) * (table_box.max_x - self.corner_inset)),
            y=float(np.sign(robot_position[1]) * (table_box.max_y - self.corner_inset)),
        )
        return spot.compute_resting_pose(surface=table, body=tab.root)


# %% running the demonstration


def main(
    execution: ExecutionMode = ExecutionMode.PHYSICS_SIMULATION,
    talking: bool = False,
    perception: bool = False,
    headless: bool = False,
    collision_avoidance: bool = True,
    scene_joints_movable: bool = False,
) -> World:
    """
    Run the demonstration.

    :param execution: What performs the plan: MuJoCo, no physics, or the real robot.
    :param talking: Whether the robot says what it is about to do.
    :param perception: Not supported by this demonstration.
    :param headless: Whether MuJoCo runs without a window.
    :param collision_avoidance: Whether the motions avoid collisions.
    :param scene_joints_movable: Whether the furniture's joints can move.
    :return: The world the HSR picked up the tab in.
    """
    parameters = RunParameters(
        execution=execution,
        talking=talking,
        perception=perception,
        headless=headless,
        collision_avoidance=collision_avoidance,
        scene_joints_movable=scene_joints_movable,
    )
    return DishwasherTabRawDemonstration.from_parameters(parameters=parameters).run()


if __name__ == "__main__":
    # Giskard rebuilds the plan from class paths and cannot import "__main__".
    import demo_pick_dishwasher_tab_raw

    demo_pick_dishwasher_tab_raw.main(**vars(RunParameters.from_command_line()))
