"""
The HSR carries a milk carton from a counter to a table in MuJoCo.

Run it from this folder::

    python demo.py
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from enum import StrEnum
from pathlib import Path

import mujoco
import numpy as np


from coraplex.demonstrations import RobotDemonstration
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import PhysicallySimulatedPlanExecutor, PlanExecutor
from coraplex.querying.grasp_closeness import GraspsByCloseness
from coraplex.robot_plans.actions.core.navigation import NavigateAction
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from coraplex.robot_plans.actions.core.placing import PlaceAction
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction, ParkArmsAction
from cramph.composites import Sequence
from cramph.context import ContextExtension, StatechartContext
from cramph.statechart import Statechart
from semantic_digital_twin.adapters.multi_sim import MujocoSim
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Milk,
    MilkCarton,
)
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from krrood_spatial_math.spatial_types import Pose3Dimensional
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.semantic_annotations import (
    SemanticAnnotationWithRootSpecification,
)
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.contact import ContactParameters
from semantic_digital_twin.world_description.geometry import Scale
from semantic_digital_twin.world_description.world_entity import Body
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from cramph.node import StatechartNode

# %% the scene


class SceneFile(StrEnum):
    """
    The files the scene is built from, as ``package://`` URIs.
    """

    MILK = "package://iai_objects/objects/milk.stl"
    """
    The mesh of the milk carton.
    """

    DISHWASHER_TAB = str(
        Path(__file__).resolve().parents[2]
        / "resources"
        / "objects"
        / "dishwasher_tab.stl"
    )
    """
    The mesh of the dishwasher tab.
    """


class SceneBody(StrEnum):
    """
    The names of the scene's bodies.
    """

    FLOOR = "floor"
    COUNTER = "counter"
    TABLE = "table"
    MILK = "milk"
    DISHWASHER_TAB = "dishwasher_tab"


@dataclass(kw_only=True)
class CarriedObject:
    """
    An object the robot carries from the counter to the table, and where it stands on
    both.
    """

    name: str
    """
    The name of the object and of its body.
    """

    annotation_type: type[IsGraspable]
    """
    The class of the object in the ontology.
    """

    mesh_file: str
    """
    The mesh of the object.
    """

    y: float = 0.0
    """
    Where the object stands along the world's y-axis, on the counter and on the table,
    in meters.
    """


class SceneAnnotation(StrEnum):
    """
    The names of the scene's annotations that are not named after their body.
    """

    MILK_CARTON = "milk_carton"


# %% the demonstration


@dataclass(kw_only=True)
class MilkTransportDemonstration(RobotDemonstration):
    """
    The HSR carries each of :attr:`carried_objects`, by default the milk, from the
    counter in front of it to the table behind it, one after the other.
    """

    used_robot: type[AbstractRobot] = HSRB

    ros_node_name: str = "hsr_milk_transport_demo"

    executor_type: type[PlanExecutor] = PhysicallySimulatedPlanExecutor

    floor: BodySpecification = field(
        default_factory=lambda: BodySpecification.box(
            name=SceneBody.FLOOR,
            scale=Scale(x=4.0, y=4.0, z=0.02),
            parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                z=-0.01
            ),
        )
    )
    """
    The floor the robot drives on.
    """

    counter: BodySpecification = field(
        default_factory=lambda: BodySpecification.box(
            name=SceneBody.COUNTER,
            scale=Scale(x=0.6, y=1.0, z=0.75),
            parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=1.0, z=0.375
            ),
        )
    )
    """
    The counter the carried objects start on, in front of the robot.
    """

    table: BodySpecification = field(
        default_factory=lambda: BodySpecification.box(
            name=SceneBody.TABLE,
            scale=Scale(x=0.6, y=1.0, z=0.7),
            parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=-1.0, z=0.35
            ),
        )
    )
    """
    The table the carried objects are carried to, behind the robot.
    """

    carried_objects: list[CarriedObject] = field(
        default_factory=lambda: [
            CarriedObject(
                name=SceneBody.MILK, annotation_type=Milk, mesh_file=SceneFile.MILK
            )
        ]
    )
    """
    The objects standing on the counter, in the order the robot carries them.
    """

    depth_behind_edge: float = 0.15
    """
    How far behind the near edge of the counter a carried object starts, and of the
    table it is set down, in meters.
    """

    standing_distance: float = 0.5
    """
    How far from a carried object the robot's base stands to take it and to set it down,
    in meters.
    """

    torso_state_while_driving: TorsoState = TorsoState.HIGH
    """
    How high the torso stands while the robot drives.
    """

    grasp_height: float = 0.05
    """
    How far above a carried object's origin the hand takes hold of it, in meters.
    """

    friction_cone: mujoco.mjtCone = mujoco.mjtCone.mjCONE_ELLIPTIC
    """
    The friction cone the contacts use: the elliptic cone is the exact one, where the
    default pyramid only approximates it and lets a held carton creep between the
    fingers.
    """

    impedance_ratio: float = 10.0
    """
    How much harder sliding is than pressing in: MuJoCo's own guidance for grasping with
    an elliptic cone.
    """

    no_slip_iterations: int = 10
    """
    Passes spent removing the slip soft contacts leave, so a held carton stays where the
    fingers hold it.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(objects=[self.floor, self.counter, self.table])

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(semantic_annotation_type=self.used_robot)

    def is_scene_populated(self, *, world: World) -> bool:
        return all(
            world.is_kinematic_structure_entity_in_world_by_name(
                name=carried_object.name
            )
            for carried_object in self.carried_objects
        )

    def populate_scene(self, *, world: World) -> None:
        """
        Stand the carried objects on the counter, free to be picked up.
        """
        counter = world.get_body_by_name(name=SceneBody.COUNTER)
        for carried_object in self.carried_objects:
            graspable = SemanticAnnotationWithRootSpecification(
                name=carried_object.name,
                semantic_annotation_type=carried_object.annotation_type,
                root_specification=BodySpecification.mesh(
                    name=carried_object.name,
                    filename=carried_object.mesh_file,
                    connection_specification=Connection6DoFSpecification(),
                ),
            ).spawn(world=world)
            if isinstance(graspable, Milk):
                with world.modify_world():
                    graspable.carton = MilkCarton(
                        name=PrefixedName(name=SceneAnnotation.MILK_CARTON),
                        root=graspable.root,
                    )
                    world.add_semantic_annotation(semantic_annotation=graspable.carton)
            ContactParameters.create_for_grasped_object().apply_to(
                bodies=[graspable.root]
            )
            graspable.root.parent_connection.origin = self.compute_resting_pose(
                surface=counter, graspable=graspable, y=carried_object.y
            ).to_coordinate_change()

    def build_context_extensions(self, *, world: World) -> list[ContextExtension]:
        return [
            RobotAccess(
                robot=world.get_semantic_annotations_by_type(
                    semantic_annotation_type=self.used_robot
                )[0]
            )
        ]

    def build_statechart(self, *, context: StatechartContext) -> Statechart:
        """
        Move the torso to :attr:`torso_state_while_driving`, park the arm, and carry
        each carried object from the counter to the table, parking the arm again after
        setting it down.
        """
        hsrb = context.require_extension(extension_type=RobotAccess).robot
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    MoveTorsoAction(torso_state=self.torso_state_while_driving),
                    ParkArmsAction(arms=hsrb.all_arms),
                    *(
                        action
                        for carried_object in self.carried_objects
                        for action in self._create_carrying_actions(
                            robot=hsrb, carried_object=carried_object
                        )
                    ),
                ]
            )
        )
        return statechart

    def build_simulation(self, *, world: World) -> MujocoSim:
        return MujocoSim(
            world=world,
            headless=self.headless,
            cone=self.friction_cone,
            impratio=self.impedance_ratio,
            noslip_iterations=self.no_slip_iterations,
        )

    def compute_resting_pose(
        self, *, surface: Body, graspable: IsGraspable, y: float = 0.0
    ) -> Pose3Dimensional:
        """
        :param surface: The counter or the table.
        :param graspable: A carried object.
        :param y: Where ``graspable`` stands along the world's y-axis, in meters.
        :return: Where ``graspable`` stands on ``surface``, :attr:`depth_behind_edge`
            behind the edge nearest the robot's start and turned the way the robot
            faces it.
        """
        world = surface._world
        surface_box = surface.collision.bounding_box_collection_in_frame(
            reference_frame=world.root
        ).bounding_box()
        graspable_box = graspable.root.collision.bounding_box_collection_in_frame(
            reference_frame=graspable.root
        ).bounding_box()
        if surface_box.min_x > 0:
            x, yaw = surface_box.min_x + self.depth_behind_edge, 0.0
        else:
            x, yaw = surface_box.max_x - self.depth_behind_edge, np.pi
        return Pose3Dimensional.from_xyz_rpy(
            x=x,
            y=y,
            z=surface_box.max_z - graspable_box.min_z,
            yaw=yaw,
            reference_frame=world.root,
        )

    def _create_carrying_actions(
        self, *, robot: AbstractRobot, carried_object: CarriedObject
    ) -> list[StatechartNode]:
        """
        :param robot: The robot, its only arm parked.
        :param carried_object: An object standing on the counter.
        :return: The actions that take ``carried_object`` from the counter, carry it to
            the table, set it down there and park the arm again.
        """
        [arm] = robot.all_arms
        world = robot._world
        graspable = world.get_semantic_annotation_by_name(name=carried_object.name)
        taking_pose = self._compute_standing_pose(
            object_pose=self.compute_resting_pose(
                surface=world.get_body_by_name(name=SceneBody.COUNTER),
                graspable=graspable,
                y=carried_object.y,
            )
        )
        target = self.compute_resting_pose(
            surface=world.get_body_by_name(name=SceneBody.TABLE),
            graspable=graspable,
            y=carried_object.y,
        )
        return [
            NavigateAction(planar_goal_pose=taking_pose),
            PickUpAction(
                grasp_candidate=self._compute_grasp(
                    standing_pose=taking_pose, graspable=graspable
                ),
                arm=arm,
            ),
            NavigateAction(
                planar_goal_pose=self._compute_standing_pose(object_pose=target)
            ),
            PlaceAction(arm=arm, graspable=graspable, goal_pose=target),
            ParkArmsAction(arms=robot.all_arms),
        ]

    def _compute_standing_pose(
        self, *, object_pose: Pose3Dimensional
    ) -> Pose2Dimensional:
        """
        :param object_pose: Where a carried object stands or is set down.
        :return: Where the robot's base stands on the floor to reach the object there,
            :attr:`standing_distance` before it and facing it.
        """
        return Pose2Dimensional.from_pose(
            pose=(
                object_pose.to_coordinate_change()
                @ HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    x=-self.standing_distance
                )
            ).pose
        )

    def _compute_grasp(
        self, *, standing_pose: Pose2Dimensional, graspable: IsGraspable
    ) -> GraspCandidate:
        """
        :param standing_pose: Where the robot stands to take ``graspable``.
        :param graspable: A carried object.
        :return: The grasp of ``graspable`` closest to the robot standing there, raised
            :attr:`grasp_height` above its origin.
        """
        [closest] = GraspsByCloseness(
            graspable=graspable, standing_position=standing_pose, number_of_grasps=1
        )()
        graspable_T_raised_grasp = (
            HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                z=self.grasp_height, reference_frame=graspable.root
            )
            @ graspable.root._world.transform(
                spatial_object=closest.grasp_pose, target_frame=graspable.root
            ).to_coordinate_change()
        )
        return replace(closest, grasp_pose=graspable_T_raised_grasp.pose)


def main(headless: bool = False) -> World:
    """
    Run the demonstration.

    :param headless: Whether the physics runs without a viewer.
    :return: The world the milk was carried in.
    """
    return MilkTransportDemonstration(headless=headless).run()


if __name__ == "__main__":
    main()
