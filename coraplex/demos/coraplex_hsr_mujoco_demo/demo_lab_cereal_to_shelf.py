"""
The HSR takes a cereal box from the dining table and puts it on the second last layer of
the cupboard across the room, choosing itself where on the layer the box goes.

Run it from this folder::

    python demo_lab_cereal_to_shelf.py
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum
from pathlib import Path

import mujoco
import numpy as np
from coraplex.demonstrations import RobotDemonstration
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import (
    KinematicallySimulatedPlanExecutor,
    PhysicallySimulatedPlanExecutor,
)
from coraplex.querying.grasp_closeness import GraspsByCloseness
from coraplex.robot_plans.actions.core.navigation import NavigateAction
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from coraplex.robot_plans.actions.core.placing import PlaceAction
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction, ParkArmsAction
from cramph.composites import Sequence
from cramph.statechart import Statechart
from krrood.entity_query_language.factories import a, variable
from krrood.patterns.path_enumeration import PathEnumeration
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Pose,
    Pose2D,
)
from semantic_digital_twin.adapters.multi_sim import MujocoSim
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.predefined_maps.kitchen_environment import KitchenEnvironment
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Cereal,
    Floor,
    Food,
    Milk,
    ShelfLayer,
)
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import Connection6DoF
from semantic_digital_twin.world_description.contact import ContactParameters
from typing_extensions import TYPE_CHECKING, Iterable

if TYPE_CHECKING:
    from coraplex.plans.executors import PlanExecutor
    from cramph.context import ContextExtension, StatechartContext
    from cramph.node import StatechartNode
    from krrood.entity_query_language.query.match import Match
    from numpy.typing import NDArray
    from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
    from semantic_digital_twin.robots.robot_parts import AbstractRobot, Arm
    from semantic_digital_twin.semantic_annotations.mixins import HasRootBody
    from semantic_digital_twin.semantic_annotations.semantic_annotations import Cabinet
    from semantic_digital_twin.specifications.semantic_annotations import (
        SemanticAnnotationWithRootSpecification,
    )
    from semantic_digital_twin.world_description.geometry import VolumetricBoundingBox
    from semantic_digital_twin.world_description.world_entity import Body
    from typing_extensions import Iterator

# %% the scene


class SceneFile(PathEnumeration):
    """
    The files the objects of the scene are built from, under the coraplex resources.
    """

    CEREAL = (
        Path(__file__).resolve().parents[2]
        / "resources"
        / "objects"
        / "breakfast_cereal.stl"
    )
    """
    The mesh of the cereal box.
    """

    MILK = Path(__file__).resolve().parents[2] / "resources" / "objects" / "milk.stl"
    """
    The mesh of the milk carton.
    """


class SceneBody(StrEnum):
    """
    The names of the scene's bodies and annotations the demonstration acts on.
    """

    CEREAL = "cereal"
    """
    The cereal box the plan puts away, which marks whether the scene was already
    populated.
    """

    MILK = "milk"
    """
    The milk carton standing on the layer the cereal is put on.
    """

    DINING_TABLE = "dining_table"
    """
    The table the cereal is taken from, across the room from the cupboard.
    """

    CUPBOARD = "cupboard"
    """
    The cupboard whose layer the cereal is put on.
    """


@dataclass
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

    yaw: float
    """
    Which way the object faces, about the z axis of the surface's body.
    """

    def compute_resting_pose(self, surface: Body, body: Body) -> Pose:
        """
        :param surface: The body whose top the object stands on.
        :param body: The body of the object.
        :return: The pose of ``body`` in the frame of ``surface`` at which its lowest
            point rests on the top of ``surface``.
        """
        surface_box = surface.collision.as_bounding_box_collection_in_frame(
            surface
        ).bounding_box()
        body_box = body.collision.as_bounding_box_collection_in_frame(
            body
        ).bounding_box()
        return Pose.from_xyz_rpy(
            x=self.x,
            y=self.y,
            z=surface_box.max_z - body_box.min_z,
            yaw=self.yaw,
            reference_frame=surface,
        )

    def spawn_object(
        self, specification: SemanticAnnotationWithRootSpecification, surface: Body
    ) -> HasRootBody:
        """
        :param specification: The object to spawn, its root free to move.
        :param surface: The body whose top the object stands on.
        :return: The object, spawned standing on ``surface`` at this spot, with the
            contacts a gripper holds it by.
        """
        world = surface._world
        standing_object = specification.spawn(world)
        ContactParameters.create_for_grasped_object().apply_to([standing_object.root])
        standing_object.root.parent_connection.origin = world.transform(
            self.compute_resting_pose(surface, standing_object.root), world.root
        ).homogeneous_matrix
        return standing_object


# %% the outline of a body on a surface


@dataclass
class Extent:
    """
    The stretch something covers along one horizontal direction.
    """

    nearest: float
    """
    The smallest distance it reaches along the direction, in meters.
    """

    farthest: float
    """
    The largest distance it reaches along the direction, in meters.
    """

    def overlaps(self, other: Extent, clearance: float) -> bool:
        """
        :param other: Another stretch along the same direction.
        :param clearance: How far this stretch is widened on both sides, in meters.
        :return: Whether the widened stretch and ``other`` share a part.
        """
        return (
            self.nearest - clearance < other.farthest
            and other.nearest < self.farthest + clearance
        )


@dataclass
class Footprint:
    """
    The outline of a body seen from above: the corners of its bounding box, in the frame
    of the surface it stands on.
    """

    corners: NDArray[np.float64]
    """
    The four corners, one per row, as their x and y.
    """

    @classmethod
    def from_bounding_box(cls, box: VolumetricBoundingBox) -> Footprint:
        """
        :param box: A bounding box, in the frame the footprint is given in.
        :return: The outline of ``box`` seen from above.
        """
        return cls(
            np.array(
                [
                    [box.min_x, box.min_y],
                    [box.min_x, box.max_y],
                    [box.max_x, box.min_y],
                    [box.max_x, box.max_y],
                ],
                dtype=float,
            )
        )

    def turned_and_moved(self, yaw: float, position: NDArray[np.float64]) -> Footprint:
        """
        :param yaw: How far the outline is turned about its origin.
        :param position: Where the origin of the outline is put.
        :return: This outline, turned by ``yaw`` and moved to ``position``.
        """
        cosine, sine = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[cosine, -sine], [sine, cosine]])
        return Footprint(self.corners @ rotation.T + position)

    def projected_extent(
        self, direction: NDArray[np.float64], origin: NDArray[np.float64]
    ) -> Extent:
        """
        :param direction: A horizontal unit vector.
        :param origin: The point the distances along ``direction`` are measured from.
        :return: The stretch this outline covers along ``direction``.
        """
        distances = (self.corners - origin) @ direction
        return Extent(nearest=float(distances.min()), farthest=float(distances.max()))

    def is_contained_in(self, box: VolumetricBoundingBox) -> bool:
        """
        :param box: A bounding box in the frame of this outline.
        :return: Whether every corner of this outline lies over ``box``.
        """
        x, y = self.corners.T
        return bool(
            np.all(
                (box.min_x <= x)
                & (x <= box.max_x)
                & (box.min_y <= y)
                & (y <= box.max_y)
            )
        )


# %% the front of a shelf layer


@dataclass(kw_only=True)
class LayerFront:
    """
    The front of a shelf layer in a cabinet, the edge of the layer the cabinet's opening
    exposes, in the frame of the layer's supporting surface.

    The layer's supporting surface has to be calculated beforehand.
    """

    layer: ShelfLayer
    """
    The layer things are put on.
    """

    cabinet: Cabinet
    """
    The cabinet holding :attr:`layer`, whose opening the hand reaches in through.
    """

    @property
    def surface_box(self) -> VolumetricBoundingBox:
        """
        The bounding box of the layer's supporting surface, in its own frame.
        """
        surface = self.layer.supporting_surface
        return surface.area.as_bounding_box_collection_in_frame(surface).bounding_box()

    @property
    def inward_direction(self) -> NDArray[np.float64]:
        """
        The horizontal unit vector from the opening into the cabinet.
        """
        world = self.layer._world
        opening = world.transform(
            self.cabinet.hole_direction, self.layer.supporting_surface
        ).to_np()[:2]
        return -opening / np.linalg.norm(opening)

    @property
    def sideways_direction(self) -> NDArray[np.float64]:
        """
        The horizontal unit vector along the front edge.
        """
        inward_x, inward_y = self.inward_direction
        return np.array([-inward_y, inward_x])

    @property
    def middle(self) -> NDArray[np.float64]:
        """
        The middle of the front edge.
        """
        box = self.surface_box
        center = np.array([(box.min_x + box.max_x) / 2, (box.min_y + box.max_y) / 2])
        depth = Footprint.from_bounding_box(box).projected_extent(
            self.inward_direction, center
        )
        return center + depth.nearest * self.inward_direction

    def compute_standing_pose(self, *, distance: float) -> Pose2D:
        """
        :param distance: How far the robot's base stands before the front edge, in
            meters.
        :return: Where the robot's base stands on the floor, ``distance`` before the
            middle of the front edge and facing into the cabinet, in the world frame.
        """
        surface = self.layer.supporting_surface
        world = surface._world
        x, y = self.middle - distance * self.inward_direction
        inward_x, inward_y = self.inward_direction
        return Pose2D.from_pose(
            world.transform(
                Pose.from_xyz_rpy(
                    x=x,
                    y=y,
                    yaw=float(np.arctan2(inward_y, inward_x)),
                    reference_frame=surface,
                ),
                world.root,
            )
        )


# %% the way a hand holds an object


@dataclass
class GraspApproach:
    """
    The direction a grasp approaches the object it is on, seen from above.
    """

    grasp: GraspCandidate
    """
    The grasp the object is held by.
    """

    def compute_object_yaw(self, approach_yaw: float) -> float:
        """
        :param approach_yaw: The way the hand is to point, about the vertical.
        :return: How the object is turned about the vertical, in the frame of
            ``approach_yaw``, for the hand holding it by :attr:`grasp` to point that way.
        """
        approach_x, approach_y = self.grasp.grasp_pose.to_np()[:2, 0]
        return float(approach_yaw - np.arctan2(approach_y, approach_x))


# %% where on the layer a held object can be put


@dataclass(kw_only=True)
class PlacePosesOnShelfLayer(Iterable[Pose]):
    """
    The poses at which a held object can be set down on a shelf layer: on free space of
    the layer and wholly on it, turned so that the hand holding it points into the
    cabinet, and reached through the opening without passing over anything on the layer.

    The pose nearest the middle of the front edge comes first.
    """

    front: LayerFront
    """
    The front of the layer the object is put on.
    """

    grasp: GraspCandidate
    """
    The grasp the object is held by.
    """

    finger_clearance: float = 0.03
    """
    How much room the way in keeps free to either side of the object, for the fingers
    holding it, in meters.
    """

    number_of_samples: int = 2000
    """
    How many points of the layer's free surface are sampled at most.
    """

    def __iter__(self) -> Iterator[Pose]:
        """
        :return: The place poses, the one nearest the middle of the front edge first.

        .. warning::
            Must stay a generator, so nothing is sampled before the first ``next``:
            EQL's ``variable`` calls :func:`iter` on its domain while the plan is built.
        """
        layer = self.front.layer
        surface = layer.supporting_surface
        world = surface._world
        held_body = self.grasp.graspable.root
        held_box = held_body.collision.as_bounding_box_collection_in_frame(
            held_body
        ).bounding_box()
        held_footprint = Footprint.from_bounding_box(held_box)
        yaw = self.held_object_yaw
        occupants = [
            Footprint.from_bounding_box(
                occupant.root.collision.as_bounding_box_collection_in_frame(
                    surface
                ).bounding_box()
            )
            for occupant in layer.objects
        ]
        free_points = layer.sample_points_from_surface(
            body_to_sample_for=self.grasp.graspable, amount=self.number_of_samples
        )
        positions = sorted(
            (point.to_np()[:2] for point in free_points),
            key=lambda position: float(np.linalg.norm(position - self.front.middle)),
        )
        for position in positions:
            footprint = held_footprint.turned_and_moved(yaw, position)
            if not footprint.is_contained_in(
                self.front.surface_box
            ) or self.is_way_in_blocked(footprint, occupants):
                continue
            yield world.transform(
                Pose.from_xyz_rpy(
                    x=position[0],
                    y=position[1],
                    z=self.front.surface_box.max_z - held_box.min_z,
                    yaw=yaw,
                    reference_frame=surface,
                ),
                world.root,
            )

    @property
    def held_object_yaw(self) -> float:
        """
        How the held object is turned about the vertical of the layer's supporting surface
        for the hand holding it by :attr:`grasp` to point into the cabinet.
        """
        inward_x, inward_y = self.front.inward_direction
        return GraspApproach(self.grasp).compute_object_yaw(
            float(np.arctan2(inward_y, inward_x))
        )

    def is_way_in_blocked(
        self, footprint: Footprint, occupants: list[Footprint]
    ) -> bool:
        """
        :param footprint: Where the object would stand on the layer.
        :param occupants: Where everything already on the layer stands.
        :return: Whether an occupant stands between ``footprint`` and the front edge,
            within :attr:`finger_clearance` of the way the object is carried in.
        """
        middle = self.front.middle
        sideways = footprint.projected_extent(self.front.sideways_direction, middle)
        depth = footprint.projected_extent(self.front.inward_direction, middle)
        return any(
            sideways.overlaps(
                occupant.projected_extent(self.front.sideways_direction, middle),
                self.finger_clearance,
            )
            and occupant.projected_extent(self.front.inward_direction, middle).nearest
            < depth.nearest
            for occupant in occupants
        )


# %% the demonstration


@dataclass(kw_only=True)
class LabCerealShelvingDemonstration(RobotDemonstration):
    """
    The HSR takes the cereal from the dining table, carries it to the cupboard across
    the room and sets it down on the cupboard's second last layer, wherever there is
    room for it that the hand reaches through the opening.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The robot that puts the cereal away.
    """

    ros_node_name: str = "hsr_lab_cereal_shelving_demo"
    """
    Name of the node this demonstration registers.
    """

    executor_type: type[PlanExecutor] = KinematicallySimulatedPlanExecutor
    """
    The executor running the plan.
    """

    collision_avoidance: bool = True
    """
    Whether collision avoidance is added to every motion state chart of this run.
    """

    scene_joints_movable: bool = False
    """
    Whether the joints of the scene can move, see
    :attr:`RobotDemonstration.scene_joints_movable`. Held still, the cupboard's doors stay
    as wide open as :meth:`populate_scene` leaves them.
    """

    robot_start: HomogeneousTransformationMatrix = field(
        default_factory=lambda: HomogeneousTransformationMatrix.from_xyz_rpy(
            x=3.5, y=4.0, yaw=np.pi / 2
        )
    )
    """
    Where the HSR stands in the kitchen before the plan begins: in the room between the
    dining table and the cupboard.
    """

    cereal_start: SpotOnSurface = field(
        default_factory=lambda: SpotOnSurface(x=0.0, y=-0.425, yaw=np.pi / 2)
    )
    """
    Where the cereal stands on the dining table before the plan begins: in the middle of
    the short edge facing the room, its narrow side towards that edge.
    """

    milk_on_layer: SpotOnSurface | None = field(
        default_factory=lambda: SpotOnSurface(x=-0.1, y=0.0, yaw=0.0)
    )
    """
    Where a milk carton stands on the layer the cereal is put on, taking up the middle of
    its front; ``None`` leaves the layer empty.
    """

    target_layer_index: int = -2
    """
    Which of the cupboard's layers, ordered from the bottom up, the cereal is put on,
    counted as a Python list is indexed: -2 is the second last.
    """

    standing_distance: float = 0.7
    """
    How far the robot's base stands from what it reaches for in front of it, in meters.
    """

    shelf_standing_distance: float = 0.75
    """
    How far before the front edge of the layer the robot's base stands to put the
    cereal on it, in meters: far enough that the cereal in the parked hand stays in
    front of the open doors, which physics does not let collision avoidance see it hit.
    """

    shelf_lining_up_distance: float = 1.2
    """
    How far before the front edge of the layer the robot's base lines up with the
    opening, to drive in between the open doors from straight ahead, in meters.
    """

    friction_cone: mujoco.mjtCone = mujoco.mjtCone.mjCONE_ELLIPTIC
    """
    The friction cone the contacts use: the elliptic cone is the exact one, where the
    default pyramid only approximates it and lets a held box creep between the fingers.
    """

    impedance_ratio: float = 2.0
    """
    How much harder sliding is than pressing in: MuJoCo's own guidance for grasping with
    an elliptic cone.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(
            semantic_annotation_type=self.used_robot,
            odometry_T_robot_start=self.map_T_scene @ self.robot_start,
        )

    def build_simulated_world(self) -> World:
        """
        Build the world of :meth:`RobotDemonstration.build_simulated_world` under a map
        root, as the lab demonstration does, with the kitchen merged in by
        :meth:`RobotDemonstration.merge_scene` and its free bodies, such as the cereal and
        the milk, hanging from the map's root, the only place physics lets a body move
        freely.
        """
        world = World.create_with_root_body()
        self.merge_scene(world=world)
        free_bodies = [
            connection.child
            for connection in world.get_connections_by_type(Connection6DoF)
            if connection.parent is not world.root
        ]
        with world.modify_world():
            for free_body in free_bodies:
                world.move_branch(free_body, world.root)
        self.robot_specification().spawn(world)
        return world

    def is_scene_populated(self, world: World) -> bool:
        return world.is_kinematic_structure_entity_in_world_by_name(SceneBody.CEREAL)

    def populate_scene(self, world: World) -> None:
        """
        Stand the cereal on the dining table, open the cupboard's doors wide, and stand
        the milk on the target layer, both free to be picked up, see
        :meth:`RobotDemonstration.populate_scene`.
        """
        table = world.get_semantic_annotation_by_name(SceneBody.DINING_TABLE).root
        self.cereal_start.spawn_object(
            Cereal.get_annotation_specification(
                name=SceneBody.CEREAL,
                root_specification=BodySpecification.mesh(
                    SceneBody.CEREAL,
                    str(SceneFile.CEREAL),
                    connection_specification=Connection6DoFSpecification(),
                ),
            ),
            table,
        )
        cupboard = world.get_semantic_annotation_by_name(SceneBody.CUPBOARD)
        for door in cupboard.doors:
            # The kitchen builds its doors closed, at zero.
            limits = door.movable_joint.dof.limits
            door.movable_joint.position = max(
                limits.lower.position, limits.upper.position, key=abs
            )
        layer = self.find_target_layer(cupboard)
        with world.modify_world():
            layer.calculate_supporting_surface()
        if self.milk_on_layer is None:
            return
        milk = self.milk_on_layer.spawn_object(
            Milk.get_annotation_specification(
                name=SceneBody.MILK,
                root_specification=BodySpecification.mesh(
                    SceneBody.MILK,
                    str(SceneFile.MILK),
                    connection_specification=Connection6DoFSpecification(),
                ),
            ),
            layer.root,
        )
        with world.modify_world():
            layer.add_object(milk)

    def acquire_world(self) -> World:
        """
        Obtain the world as :meth:`RobotDemonstration.acquire_world` does, in which the
        whole HSR may touch the food throughout the run, as physics never counts a carried
        object as held, so avoiding the one in the hand would push the base away from it,
        and the whole HSR may touch the kitchen's floors.
        """
        world = super().acquire_world()
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        with world.modify_world():
            world.collision_manager.add_ignore_collision_rule(
                AllowCollisionBetweenGroups(
                    body_group_a=robot.bodies_with_collision,
                    body_group_b=[
                        food.root
                        for food in world.get_semantic_annotations_by_type(Food)
                    ],
                )
            )
            world.collision_manager.add_ignore_collision_rule(
                AllowCollisionBetweenGroups(
                    body_group_a=robot.bodies_with_collision,
                    body_group_b=[
                        floor.root
                        for floor in world.get_semantic_annotations_by_type(Floor)
                    ],
                )
            )
        return world

    def build_simulation(self, world: World) -> MujocoSim:
        """
        Build the physics of :meth:`RobotDemonstration.build_simulation` with the contacts
        of :attr:`friction_cone` and :attr:`impedance_ratio`.
        """
        return MujocoSim(
            world=world,
            headless=self.headless,
            cone=self.friction_cone,
            impratio=self.impedance_ratio,
        )

    def build_context_extensions(self, world: World) -> list[ContextExtension]:
        return [
            RobotAccess(
                robot=world.get_semantic_annotations_by_type(self.used_robot)[0]
            )
        ]

    def build_statechart(self, context: StatechartContext) -> Statechart:
        """
        Run the steps of :meth:`create_steps` one after the other, see
        :meth:`RobotDemonstration.build_statechart`.
        """
        [arm] = context.require_extension(extension_type=RobotAccess).robot.all_arms
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(nodes=self.create_steps(world=context.world, arm=arm))
        )
        return statechart

    def create_steps(self, *, world: World, arm: Arm) -> list[StatechartNode | Match]:
        """
        :param world: The world the plan is built in.
        :param arm: The arm that carries the objects.
        :return: The steps of the plan, in order: parking the arm and putting the cereal
            on the shelf.
        """
        return [
            ParkArmsAction(arms=[arm]),
            *self.create_cereal_shelving_steps(
                world=world, front=self.find_layer_front(world), arm=arm
            ),
        ]

    def find_layer_front(self, world: World) -> LayerFront:
        """
        :param world: The world the plan is built in.
        :return: The front of the cupboard's layer at :attr:`target_layer_index`.
        """
        cupboard = world.get_semantic_annotation_by_name(SceneBody.CUPBOARD)
        return LayerFront(layer=self.find_target_layer(cupboard), cabinet=cupboard)

    def create_cereal_shelving_steps(
        self, *, world: World, front: LayerFront, arm: Arm
    ) -> list[StatechartNode | Match]:
        """
        :param world: The world the plan is built in.
        :param front: The front of the layer the cereal is put on.
        :param arm: The arm that carries the cereal.
        :return: The steps taking the cereal from the table by the grasp closest to where
            the robot stands there, setting it down at the first of the
            :class:`PlacePosesOnShelfLayer` that succeeds, and backing away from the
            cupboard.
        """
        cereal = world.get_semantic_annotation_by_name(SceneBody.CEREAL)
        taking_pose = self.compute_reaching_pose(target_pose=cereal.root.global_pose)
        [grasp] = GraspsByCloseness(
            graspable=cereal, standing_position=taking_pose, number_of_grasps=1
        )()
        lining_up_pose = front.compute_standing_pose(
            distance=self.shelf_lining_up_distance
        )
        return [
            *self.create_taking_steps(standing_pose=taking_pose, grasp=grasp, arm=arm),
            NavigateAction(planar_goal_pose=lining_up_pose),
            NavigateAction(
                planar_goal_pose=front.compute_standing_pose(
                    distance=self.shelf_standing_distance
                )
            ),
            a(PlaceAction)(
                arm=arm,
                graspable=cereal,
                goal_pose=variable(
                    Pose,
                    domain=PlacePosesOnShelfLayer(front=front, grasp=grasp),
                ),
            ),
            ParkArmsAction(arms=[arm]),
            NavigateAction(planar_goal_pose=lining_up_pose),
        ]

    def create_taking_steps(
        self, *, standing_pose: Pose2D, grasp: GraspCandidate, arm: Arm
    ) -> list[StatechartNode]:
        """
        :param standing_pose: Where the robot's base stands at the table.
        :param grasp: The grasp the object is taken by.
        :param arm: The arm that takes the object.
        :return: The steps driving to ``standing_pose``, taking the object with the torso
            raised, and parking the arm with the torso lowered to carry it.
        """
        return [
            NavigateAction(planar_goal_pose=standing_pose),
            MoveTorsoAction(torso_state=TorsoState.HIGH),
            PickUpAction(grasp_candidate=grasp, arm=arm),
            ParkArmsAction(arms=[arm]),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    def find_target_layer(self, cabinet: Cabinet) -> ShelfLayer:
        """
        :param cabinet: The cabinet whose layers are searched.
        :return: The layer of ``cabinet`` at :attr:`target_layer_index`, the layers
            ordered from the bottom up.
        """
        layers = sorted(
            cabinet.get_objects_of_type(ShelfLayer),
            key=lambda layer: float(layer.root.global_pose.z),
        )
        return layers[self.target_layer_index]

    def compute_reaching_pose(self, *, target_pose: Pose) -> Pose2D:
        """
        :param target_pose: What the robot reaches for, in the world frame.
        :return: Where the robot's base stands on the floor to reach ``target_pose``,
            :attr:`standing_distance` behind it along its x axis and facing along that
            axis.
        """
        return Pose2D.from_pose(
            (
                target_pose.homogeneous_matrix
                @ HomogeneousTransformationMatrix.from_xyz_rpy(
                    x=-self.standing_distance
                )
            ).pose
        )


def main(
    executor_type: type[PlanExecutor] = KinematicallySimulatedPlanExecutor,
    collision_avoidance: bool = True,
    debug: bool = False,
    headless: bool = False,
) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :param collision_avoidance: Whether the statechart avoids collisions.
    :param debug: Whether to run in debug mode, publishing every copy of the world a
        candidate is tried in.
    :param headless: Whether the physics runs without a viewer.
    :return: The world the cereal was put away in.
    """
    return LabCerealShelvingDemonstration(
        executor_type=executor_type,
        collision_avoidance=collision_avoidance,
        debug=debug,
        headless=headless,
        scene_joints_movable=False,
    ).run()


if __name__ == "__main__":
    main()
