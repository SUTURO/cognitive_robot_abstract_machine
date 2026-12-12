"""
The HSR clears the dining table of the kitchen environment: it drives to the table, says
what it sees on it and where, puts the cereal on the cupboard's shelf layer whose
objects are closest to it in the ontology, saying what stands on each layer and why it
chose one, and throws the other object into the trash can beside the table.

In simulation it sees the world model and only logs what it says; on the real HSR,
RoboKudo sees for it and the HSR says the sentences out loud. Run it from this folder::

    python demo_pick_and_place_m1.py

On the real HSR, start Giskard and, with the YOLO weights in the ``models`` folder of
the perception demos, RoboKudo from ``perception/robot`` beforehand::

    python -m robokudo.scripts.main _ae shelf_objects _ros_pkg perception_m1_robokudo
"""

from __future__ import annotations

import re
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum, StrEnum
from importlib.util import find_spec
from itertools import groupby
from pathlib import Path

import mujoco
import numpy as np
import trimesh
from coraplex.demonstrations import RobotDemonstration
from coraplex.perception import (
    Detection,
    PerceptionQuery,
    RoboKudoQuerying,
    WorldPerception,
)
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import (
    PhysicallySimulatedPlanExecutor,
    RealRobotPlanExecutor,
    SimulatedPlanExecutor,
)
from coraplex.querying.grasp_closeness import GraspsByCloseness
from coraplex.robot_plans.actions.core.navigation import (
    LookAtAction,
    NavigateAction,
    PathPlanningNavigateAction,
)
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
from rclpy.action import ActionClient
from robokudo.annotators.detected_objects_announcer import RobotVoiceInput
from robokudo.annotators.exceptions import RobotVoiceMessagesUnavailable
from robokudo_msgs.msg import ObjectDesignator
from rosidl_runtime_py.utilities import get_action, get_message
from semantic_digital_twin.adapters.multi_sim import MujocoSim
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.predefined_maps.kitchen_environment import KitchenEnvironment
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Bowl,
    Cereal,
    Cup,
    Cutlery,
    DiningTable,
    Floor,
    Food,
    Mug,
    Plate,
    Pringles,
    Produce,
    ShelfLayer,
    TrashCan,
)
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world_description.connections import (
    Connection6DoF,
    FixedConnection,
)
from semantic_digital_twin.world_description.contact import ContactParameters
from semantic_digital_twin.world_description.geometry import (
    Cylinder,
    Mesh,
    VolumetricBoundingBox,
)
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from typing_extensions import TYPE_CHECKING, Iterable

from exceptions import ObjectToDiscardNotSeen, ObjectToShelveNotSeen
from perception.robot.shelf_ontology import (
    BreakfastCereal,
    BreakfastMilk,
    Condiment,
    Drink,
    PantryFood,
    ShelfMatch,
    ShelfNeighbour,
    Snack,
    Soda,
)
from speech.voice import RobotVoiceAction

if TYPE_CHECKING:
    from coraplex.plans.executors import PlanExecutor
    from cramph.context import ContextExtension, StatechartContext
    from cramph.node import StatechartNode
    from krrood.entity_query_language.query.match import Match
    from numpy.typing import NDArray
    from rclpy.node import Node
    from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
    from semantic_digital_twin.robots.robot_parts import AbstractRobot, Arm
    from semantic_digital_twin.semantic_annotations.mixins import HasRootBody
    from semantic_digital_twin.semantic_annotations.semantic_annotations import (
        Cabinet,
    )
    from semantic_digital_twin.specifications.semantic_annotations import (
        SemanticAnnotationWithRootSpecification,
    )
    from semantic_digital_twin.world import World
    from semantic_digital_twin.world_description.world_entity import Body
    from typing_extensions import Iterator

# %% the scene


class ResourceDirectory(PathEnumeration):
    """
    The folders of the coraplex resources the demo reads, found relative to this file.
    """

    OBJECTS = Path(__file__).resolve().parents[2] / "resources" / "objects"
    """
    The meshes of household objects.
    """


class SceneFile(PathEnumeration):
    """
    The meshes of the objects the demo adds to the kitchen.
    """

    CEREAL = ResourceDirectory.OBJECTS / "breakfast_cereal.stl"
    MILK = ResourceDirectory.OBJECTS / "milk.stl"
    SODA = ResourceDirectory.OBJECTS / "Static_CokeBottle.stl"
    BOWL = ResourceDirectory.OBJECTS / "bowl.stl"
    CUP = ResourceDirectory.OBJECTS / "jeroen_cup.stl"


class SceneBody(StrEnum):
    """
    The names of the scene's bodies the demonstration relies on.

    .. note:: Name a body or annotation with a member's :attr:`value`: Giskard cannot
        import this enum, so a world update naming a member fails to apply there.
    """

    CUPBOARD = "cupboard"
    """
    The cupboard with shelf layers behind two doors, in the office beside the dining
    table.
    """

    CUPBOARD_SHELF_LAYER = "cupboard_shelf"
    """
    The beginning of the names of the shelf layers added to the cupboard, as the kitchen
    names its own.
    """

    CHIPS = "chips"
    """
    The chips can standing on the dining table, which the robot throws away.
    """

    CEREAL = "cereal"
    """
    The cereal box standing on the dining table, which the robot puts on a shelf layer.
    """

    MILK = "milk"
    SODA = "soda"
    BOWL = "bowl"
    CUP = "cup"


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

    def compute_resting_pose(self, *, surface: Body, body: Body) -> Pose:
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
        self, *, specification: SemanticAnnotationWithRootSpecification, surface: Body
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
            self.compute_resting_pose(surface=surface, body=standing_object.root),
            world.root,
        ).homogeneous_matrix
        return standing_object


@dataclass(kw_only=True)
class ObjectPlacement:
    """
    An object the demo adds to the kitchen from its mesh, and where it stands.
    """

    annotation_type: type[IsGraspable]
    """
    The class of the object in the ontology.
    """

    body_name: SceneBody
    """
    The name of the object's body.
    """

    mesh_file: SceneFile
    """
    The mesh of the object.
    """

    spot: SpotOnSurface
    """
    Where the object stands on its surface.
    """

    def spawn_on_surface(self, *, surface: Body) -> HasRootBody:
        """
        :param surface: The body whose top the object stands on.
        :return: The object, spawned free to move at :attr:`spot` on ``surface``.
        """
        return self.spot.spawn_object(
            specification=self.annotation_type.get_annotation_specification(
                name=self.body_name.value,
                root_specification=BodySpecification.mesh(
                    self.body_name.value,
                    str(self.mesh_file),
                    connection_specification=Connection6DoFSpecification(),
                ),
            ),
            surface=surface,
        )


@dataclass(kw_only=True)
class ShelfLayerView:
    """
    A shelf layer of the cupboard, and how the robot raises its torso to look at it.
    """

    height: float
    """
    How high above the floor the top of the shelf layer lies, in meters.
    """

    torso_state: TorsoState
    """
    How far the robot raises its torso while it looks at the shelf layer.
    """


# %% the outline of a body on a surface


@dataclass(kw_only=True)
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

    def overlaps(self, *, other: Extent, clearance: float) -> bool:
        """
        :param other: Another stretch along the same direction.
        :param clearance: How far this stretch is widened on both sides, in meters.
        :return: Whether the widened stretch and ``other`` share a part.
        """
        return (
            self.nearest - clearance < other.farthest
            and other.nearest < self.farthest + clearance
        )


@dataclass(kw_only=True)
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
    def from_bounding_box(cls, *, box: VolumetricBoundingBox) -> Footprint:
        """
        :param box: A bounding box, in the frame the footprint is given in.
        :return: The outline of ``box`` seen from above.
        """
        return cls(
            corners=np.array(
                [
                    [box.min_x, box.min_y],
                    [box.min_x, box.max_y],
                    [box.max_x, box.min_y],
                    [box.max_x, box.max_y],
                ],
                dtype=float,
            )
        )

    def turned_and_moved(
        self, *, yaw: float, position: NDArray[np.float64]
    ) -> Footprint:
        """
        :param yaw: How far the outline is turned about its origin.
        :param position: Where the origin of the outline is put.
        :return: This outline, turned by ``yaw`` and moved to ``position``.
        """
        cosine, sine = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[cosine, -sine], [sine, cosine]])
        return Footprint(corners=self.corners @ rotation.T + position)

    def projected_extent(
        self, *, direction: NDArray[np.float64], origin: NDArray[np.float64]
    ) -> Extent:
        """
        :param direction: A horizontal unit vector.
        :param origin: The point the distances along ``direction`` are measured from.
        :return: The stretch this outline covers along ``direction``.
        """
        distances = (self.corners - origin) @ direction
        return Extent(nearest=float(distances.min()), farthest=float(distances.max()))

    def is_contained_in(self, *, box: VolumetricBoundingBox) -> bool:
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
        depth = Footprint.from_bounding_box(box=box).projected_extent(
            direction=self.inward_direction, origin=center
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


@dataclass(kw_only=True)
class GraspApproach:
    """
    The direction a grasp approaches the object it is on, seen from above.
    """

    grasp: GraspCandidate
    """
    The grasp the object is held by.
    """

    def compute_object_yaw(self, *, approach_yaw: float) -> float:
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
        held_footprint = Footprint.from_bounding_box(box=held_box)
        yaw = self.held_object_yaw
        occupants = [
            Footprint.from_bounding_box(
                box=occupant.root.collision.as_bounding_box_collection_in_frame(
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
            footprint = held_footprint.turned_and_moved(yaw=yaw, position=position)
            if not footprint.is_contained_in(
                box=self.front.surface_box
            ) or self.is_way_in_blocked(footprint=footprint, occupants=occupants):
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
        How the held object is turned about the vertical of the layer's supporting
        surface for the hand holding it by :attr:`grasp` to point into the cabinet.
        """
        inward_x, inward_y = self.front.inward_direction
        return GraspApproach(grasp=self.grasp).compute_object_yaw(
            approach_yaw=float(np.arctan2(inward_y, inward_x))
        )

    def is_way_in_blocked(
        self, *, footprint: Footprint, occupants: list[Footprint]
    ) -> bool:
        """
        :param footprint: Where the object would stand on the layer.
        :param occupants: Where everything already on the layer stands.
        :return: Whether an occupant stands between ``footprint`` and the front edge,
            within :attr:`finger_clearance` of the way the object is carried in.
        """
        middle = self.front.middle
        sideways = footprint.projected_extent(
            direction=self.front.sideways_direction, origin=middle
        )
        depth = footprint.projected_extent(
            direction=self.front.inward_direction, origin=middle
        )
        return any(
            sideways.overlaps(
                other=occupant.projected_extent(
                    direction=self.front.sideways_direction, origin=middle
                ),
                clearance=self.finger_clearance,
            )
            and occupant.projected_extent(
                direction=self.front.inward_direction, origin=middle
            ).nearest
            < depth.nearest
            for occupant in occupants
        )


# %% what the robot sees


class HorizontalRegion(StrEnum):
    """
    The third of a width, such as a table top or a shelf layer, an object lies in, as
    the robot sees it, by the phrase that locates the object there.
    """

    LEFT = "on the left"
    MIDDLE = "in the middle"
    RIGHT = "on the right"

    @classmethod
    def from_horizontal_fraction(
        cls, *, horizontal_fraction: float
    ) -> HorizontalRegion:
        """
        :param horizontal_fraction: Where across the width a point lies, from 0 at the
            left edge to 1 at the right edge; points beyond an edge lie in the outer
            third.
        :return: The region the point lies in.
        """
        regions = list(cls)
        index = min(int(horizontal_fraction * len(regions)), len(regions) - 1)
        return regions[max(index, 0)]


@dataclass(kw_only=True)
class SeenObject:
    """
    An object the robot sees, as its perception names, categorizes and poses it.
    """

    class_name: str
    """
    The class the object is seen as, its words joined by underscores.
    """

    category: type[IsGraspable]
    """
    The most specific category of the object in the ontology.
    """

    pose: Pose
    """
    Where the object stands, in the world frame.
    """

    @property
    def spoken_class_name(self) -> str:
        """
        The class of the object, as the robot says it.
        """
        return self.class_name.replace("_", " ")


@dataclass(kw_only=True)
class LocatedObject:
    """
    A seen object and the third of a width it lies in, as the robot sees it.
    """

    seen_object: SeenObject
    """
    The object.
    """

    region: HorizontalRegion
    """
    The third of the width the object lies in.
    """

    def describe(self) -> str:
        """
        :return: The object with its English article and where it lies, such as "an
            apple on the left".
        """
        spoken_class_name = self.seen_object.spoken_class_name
        article = "an" if spoken_class_name[0] in "aeiou" else "a"
        return f"{article} {spoken_class_name} {self.region}"

    @classmethod
    def join_descriptions(
        cls, *, located_objects: list[LocatedObject], unnamed_object_count: int = 0
    ) -> str:
        """
        :param located_objects: The objects to name, in the order they are named.
        :param unnamed_object_count: How many more objects are only counted.
        :return: The descriptions of ``located_objects`` as one English enumeration, such
            as "a cup on the left, an apple in the middle and 2 more objects".
        """
        phrases = [located_object.describe() for located_object in located_objects]
        if unnamed_object_count == 1:
            phrases.append("1 more object")
        if unnamed_object_count > 1:
            phrases.append(f"{unnamed_object_count} more objects")
        if len(phrases) == 1:
            return phrases[0]
        return f"{', '.join(phrases[:-1])} and {phrases[-1]}"


@dataclass(kw_only=True)
class SurveyedArea:
    """
    The space above a horizontal surface in which the robot looks for objects.
    """

    region: VolumetricBoundingBox
    """
    The space, as a box in the world frame.
    """

    @classmethod
    def from_surface(cls, *, surface: Body, height: float) -> SurveyedArea:
        """
        :param surface: The body whose top the objects stand on.
        :param height: How far above the top of ``surface`` the space reaches, in meters.
        :return: The space above the top of ``surface``, as wide as ``surface``.
        """
        world = surface._world
        surface_box = surface.collision.as_bounding_box_collection_in_frame(
            world.root
        ).bounding_box()
        return cls(
            region=VolumetricBoundingBox(
                origin=HomogeneousTransformationMatrix(reference_frame=world.root),
                min_x=surface_box.min_x,
                min_y=surface_box.min_y,
                min_z=surface_box.max_z,
                max_x=surface_box.max_x,
                max_y=surface_box.max_y,
                max_z=surface_box.max_z + height,
            )
        )

    def compute_look_target(self, *, height_above_bottom: float) -> Pose:
        """
        :param height_above_bottom: How far above the bottom of the space the robot
            looks, in meters.
        :return: The middle of the space, ``height_above_bottom`` above its bottom.
        """
        return Pose.from_xyz_rpy(
            x=(self.region.min_x + self.region.max_x) / 2,
            y=(self.region.min_y + self.region.max_y) / 2,
            z=self.region.min_z + height_above_bottom,
            reference_frame=self.region.origin.reference_frame,
        )

    def locate_from_left(
        self, *, seen_objects: list[SeenObject], robot: AbstractRobot
    ) -> list[LocatedObject]:
        """
        :param seen_objects: Objects the robot sees in this space.
        :param robot: The robot looking at this space.
        :return: The objects from left to right as the robot sees them, each with the
            third of the space's width across the robot's view it lies in.
        """
        world = robot._world
        corner_sideways = [
            float(
                world.transform(
                    Pose.from_xyz_rpy(
                        x=x, y=y, reference_frame=self.region.origin.reference_frame
                    ),
                    robot.root,
                ).y
            )
            for x in (self.region.min_x, self.region.max_x)
            for y in (self.region.min_y, self.region.max_y)
        ]
        left_edge, right_edge = max(corner_sideways), min(corner_sideways)
        sideways_by_object = [
            (seen_object, float(world.transform(seen_object.pose, robot.root).y))
            for seen_object in seen_objects
        ]
        return [
            LocatedObject(
                seen_object=seen_object,
                region=HorizontalRegion.from_horizontal_fraction(
                    horizontal_fraction=(left_edge - sideways)
                    / (left_edge - right_edge)
                ),
            )
            for seen_object, sideways in sorted(
                sideways_by_object, key=lambda pair: pair[1], reverse=True
            )
        ]


# %% the categories of the classes the YOLO model detects


@dataclass(kw_only=True, frozen=True)
class ClassNameCategory:
    """
    The category in the ontology of the classes whose names begin alike.
    """

    class_name_prefixes: tuple[str, ...]
    """
    The beginnings of the names of the classes in :attr:`category`.
    """

    category: type[IsGraspable]
    """
    The category of the classes.
    """


class DetectedObjectCategory(Enum):
    """
    The categories in the ontology of the classes the YOLO model detects.
    """

    BREAKFAST_CEREAL = ClassNameCategory(
        class_name_prefixes=("cereal_", "muesli_"), category=BreakfastCereal
    )
    BREAKFAST_MILK = ClassNameCategory(
        class_name_prefixes=("milk_", "buttermilk_", "sojadrink_"),
        category=BreakfastMilk,
    )
    DRINK = ClassNameCategory(
        class_name_prefixes=("soda_", "juice_", "water_", "icetea_", "energy"),
        category=Drink,
    )
    SNACK = ClassNameCategory(
        class_name_prefixes=(
            "chips_",
            "candy_",
            "cracker_",
            "wafer_",
            "honeywafers_",
            "liquorice_",
            "marshmallow_",
            "trail_mix",
        ),
        category=Snack,
    )
    CONDIMENT = ClassNameCategory(
        class_name_prefixes=(
            "mayonnaise_",
            "mustard_",
            "ketchup_",
            "salt_",
            "seasalt_",
            "mill_salt",
            "oregano_",
            "sauce_",
        ),
        category=Condiment,
    )
    PANTRY_FOOD = ClassNameCategory(
        class_name_prefixes=(
            "tomatosoup_",
            "soup_",
            "corn_",
            "fish_tuna",
            "pottedmeat_",
            "sausage_",
            "vegetables_",
            "pasta_",
            "spaghetti_",
            "rice_",
            "sugar_",
            "pancakemix_",
            "gelatine_",
            "pudding_",
            "groundcoffee_",
            "cappuccinopowder_",
            "tea_",
            "teabag_",
            "sprinkles_",
        ),
        category=PantryFood,
    )
    PRODUCE = ClassNameCategory(
        class_name_prefixes=(
            "apple",
            "banana",
            "cucumber",
            "grapes",
            "lemon",
            "orange",
            "peach",
            "pear",
            "plum",
            "strawberry",
            "tangerine",
            "zucchini",
        ),
        category=Produce,
    )
    CUP = ClassNameCategory(class_name_prefixes=("cup_",), category=Cup)
    MUG = ClassNameCategory(class_name_prefixes=("mug_",), category=Mug)
    BOWL = ClassNameCategory(class_name_prefixes=("bowl_",), category=Bowl)
    PLATE = ClassNameCategory(class_name_prefixes=("plate_", "saucer_"), category=Plate)
    CUTLERY = ClassNameCategory(
        class_name_prefixes=("fork_", "knife_", "spoon_"), category=Cutlery
    )

    @classmethod
    def categorize(cls, *, class_name: str) -> type[IsGraspable]:
        """
        :param class_name: A class the YOLO model detects.
        :return: The category of ``class_name``, or :class:`IsGraspable` if no member
            names it.
        """
        return next(
            (
                member.value.category
                for member in cls
                if class_name.startswith(member.value.class_name_prefixes)
            ),
            IsGraspable,
        )


# %% the perception the robot sees through


class ObjectSurvey(ABC):
    """
    What the robot sees the objects in an area through.
    """

    @abstractmethod
    def survey_objects(self, *, area: SurveyedArea) -> list[SeenObject]:
        """
        :param area: The space the robot looks at.
        :return: The objects the robot sees in ``area``.
        """

    @abstractmethod
    def record_sighting(
        self, *, seen_object: SeenObject, world_object: HasRootBody
    ) -> None:
        """
        Make the world hold ``world_object`` where ``seen_object`` was seen.

        :param seen_object: An object the robot saw.
        :param world_object: The object of the world the robot saw as ``seen_object``.
        """


@dataclass(kw_only=True)
class WorldModelSurvey(ObjectSurvey):
    """
    Sees what a perfect camera of the robot would see: the graspable objects of the
    world model in the area that are in view of the robot's camera.
    """

    robot: AbstractRobot
    """
    The robot whose camera sees.
    """

    def survey_objects(self, *, area: SurveyedArea) -> list[SeenObject]:
        world = self.robot._world
        detections = WorldPerception().look_for(
            PerceptionQuery(
                semantic_annotation=IsGraspable,
                region=area.region,
                robot=self.robot,
                world=world,
            )
        )
        return [
            SeenObject(
                class_name=re.sub(
                    r"(?<!^)(?=[A-Z])", "_", detection.semantic_annotation.__name__
                ).lower(),
                category=detection.semantic_annotation,
                pose=world.transform(detection.pose, world.root),
            )
            for detection in detections
        ]

    def record_sighting(
        self, *, seen_object: SeenObject, world_object: HasRootBody
    ) -> None:
        """
        Leaves the world as it is: what was seen is where the world holds it.
        """


@dataclass(kw_only=True)
class RoboKudoSurvey(ObjectSurvey):
    """
    Sees through a running RoboKudo pipeline that classifies the objects with the YOLO
    model and poses them.
    """

    querying: RoboKudoQuerying
    """
    How the pipeline is asked.
    """

    world: World
    """
    The world the poses RoboKudo answers with are resolved in.
    """

    def survey_objects(self, *, area: SurveyedArea) -> list[SeenObject]:
        seen_objects = []
        logger = self.querying.ros_node.get_logger()
        designators = self.querying.ask(ObjectDesignator())
        logger.info(f"RoboKudo answered with {len(designators)} objects.")
        for designator in designators:
            if not designator.pose:
                logger.info(f"Dropped {designator.type}: RoboKudo gave it no pose.")
                continue
            pose = self.world.transform(
                RoboKudoQuerying.pose_in(self.world, designator.pose[0]),
                self.world.root,
            )
            position = pose.position.to_np()[:3].round(3).tolist()
            if not area.region.contains(pose.position):
                logger.info(
                    f"Dropped {designator.type} at {position}: outside the surveyed "
                    f"area."
                )
                continue
            logger.info(f"Kept {designator.type} at {position}.")
            seen_objects.append(
                SeenObject(
                    class_name=designator.type,
                    category=DetectedObjectCategory.categorize(
                        class_name=designator.type
                    ),
                    pose=pose,
                )
            )
        return seen_objects

    def record_sighting(
        self, *, seen_object: SeenObject, world_object: HasRootBody
    ) -> None:
        Detection(
            semantic_annotation=type(world_object), pose=seen_object.pose
        ).apply_to(self.world)


# %% what the robot says


class Voice(ABC):
    """
    How the robot says a sentence.
    """

    @abstractmethod
    def say(self, *, sentence: str) -> None:
        """
        :param sentence: What the robot says, in English.
        """


@dataclass(kw_only=True)
class LoggingVoice(Voice):
    """
    Says a sentence by logging it, for a robot that has no speech engine.
    """

    ros_node: Node
    """
    The node whose logger writes the sentences.
    """

    def say(self, *, sentence: str) -> None:
        self.ros_node.get_logger().info(sentence)


@dataclass(kw_only=True)
class RobotVoice(LoggingVoice):
    """
    Says a sentence through the speech engine of the real HSR, and logs it.
    """

    voice_connection_timeout: float = 2.0
    """
    How long the robot waits for its speech engine to listen before it leaves a sentence
    unsaid, in seconds.
    """

    talk_request_client: ActionClient = field(init=False)
    """
    The client that hands the sentences to the robot's speech engine.
    """

    def __post_init__(self) -> None:
        """
        :raises RobotVoiceMessagesUnavailable: If the robot's ROS workspace is not
            sourced.
        """
        if find_spec(RobotVoiceInput.MESSAGE.split("/")[0]) is None:
            raise RobotVoiceMessagesUnavailable(message_type=RobotVoiceInput.MESSAGE)
        self.talk_request_client = ActionClient(
            self.ros_node,
            get_action(RobotVoiceAction.INTERFACE),
            RobotVoiceAction.SERVER,
        )

    def say(self, *, sentence: str) -> None:
        """
        Does what :meth:`LoggingVoice.say` does, and has the robot say ``sentence``,
        returning once the sentence is said.
        """
        super().say(sentence=sentence)
        if not self.talk_request_client.wait_for_server(
            timeout_sec=self.voice_connection_timeout
        ):
            self.ros_node.get_logger().warning(
                f"No speech engine serves {RobotVoiceAction.SERVER}; left unsaid."
            )
            return
        voice_message_type = get_message(RobotVoiceInput.MESSAGE)
        # The speech engine cuts off the sentence it says as soon as the next arrives.
        self.talk_request_client.send_goal(
            get_action(RobotVoiceAction.INTERFACE).Goal(
                data=voice_message_type(
                    language=voice_message_type.ENGLISH, sentence=sentence
                )
            )
        )


# %% what the robot says right before it acts


class Announcement(StrEnum):
    """
    What the HSR says right before it starts an action, with ``{object_name}`` filled in
    with the spoken name of the object it handles.
    """

    DRIVING_TO_DINING_TABLE = "I will drive to the dining table."
    """
    Before the HSR drives along a planned path to the dining table.
    """

    PICKING_UP = "I will pick up the {object_name}."
    """
    Before the HSR picks up an object from the dining table.
    """

    PLACING_ON_SHELF = "I will put the {object_name} on the shelf."
    """
    Before the HSR sets the object it holds down on a shelf layer.
    """

    THROWING_AWAY = "I will throw the {object_name} into the trash can."
    """
    Before the HSR lets go of the object it holds over the trash can.
    """

    def about(self, *, object_name: str) -> str:
        """
        :param object_name: The spoken name of the object the action handles.
        :return: The announcement about ``object_name``.
        """
        return self.format(object_name=object_name)


# %% what the robot makes of what it sees


@dataclass(kw_only=True)
class TableClearing:
    """
    What the robot does with the objects it sees on the dining table: it puts one on a
    shelf layer and throws another away.
    """

    shelved_object: SeenObject
    """
    The object the robot puts on a shelf layer.
    """

    discarded_object: SeenObject
    """
    The object the robot throws into the trash can.
    """

    @classmethod
    def from_seen_objects(
        cls, *, seen_objects: list[SeenObject], shelved_category: type[IsGraspable]
    ) -> TableClearing:
        """
        :param seen_objects: The objects the robot sees on the dining table.
        :param shelved_category: The category of the objects that belong on a shelf.
        :return: The first seen object of ``shelved_category`` to put on a shelf, and
            the first of any other category to throw away.
        :raises ObjectToShelveNotSeen: If no seen object is of ``shelved_category``.
        :raises ObjectToDiscardNotSeen: If every seen object is of ``shelved_category``.
        """
        seen_class_names = [seen_object.class_name for seen_object in seen_objects]
        shelved_objects = [
            seen_object
            for seen_object in seen_objects
            if issubclass(seen_object.category, shelved_category)
        ]
        if not shelved_objects:
            raise ObjectToShelveNotSeen(
                shelved_category=shelved_category, seen_class_names=seen_class_names
            )
        discarded_objects = [
            seen_object
            for seen_object in seen_objects
            if not issubclass(seen_object.category, shelved_category)
        ]
        if not discarded_objects:
            raise ObjectToDiscardNotSeen(
                shelved_category=shelved_category, seen_class_names=seen_class_names
            )
        return cls(
            shelved_object=shelved_objects[0], discarded_object=discarded_objects[0]
        )

    def describe(self) -> str:
        """
        :return: A sentence saying what the robot does with the two objects, such as "I
            will put the cereal on a shelf and throw the chips into the trash can."
        """
        return (
            f"I will put the {self.shelved_object.spoken_class_name} on a shelf and "
            f"throw the {self.discarded_object.spoken_class_name} into the trash can."
        )


@dataclass(kw_only=True)
class ShelfContents:
    """
    The objects the robot sees on one shelf layer.
    """

    shelf_number: int
    """
    Which shelf layer it is, counted from 1 at the top.
    """

    objects: list[LocatedObject]
    """
    The objects on the shelf layer, from left to right.
    """

    def describe(self, *, objects_said: int) -> str:
        """
        :param objects_said: How many objects the sentence names at most; the others
            it only counts.
        :return: A sentence naming the objects on the shelf layer from left to right and
            where they stand, such as "Shelf 1 from the top has a milk ja pack on the
            left and 2 more objects."
        """
        shelf = f"Shelf {self.shelf_number} from the top"
        if not self.objects:
            return f"{shelf} is empty."
        enumeration = LocatedObject.join_descriptions(
            located_objects=self.objects[:objects_said],
            unnamed_object_count=max(len(self.objects) - objects_said, 0),
        )
        return f"{shelf} has {enumeration}."

    def to_shelf_match(self, *, stored_category: type[IsGraspable]) -> ShelfMatch:
        """
        :param stored_category: The category of the object to put away.
        :return: How well the object to put away fits onto this shelf layer.
        """
        return ShelfMatch.from_neighbours(
            shelf_number=self.shelf_number,
            neighbours=[
                ShelfNeighbour(
                    spoken_name=located_object.seen_object.spoken_class_name,
                    category=located_object.seen_object.category,
                )
                for located_object in self.objects
            ],
            stored_category=stored_category,
        )


# %% the demonstration


@dataclass(kw_only=True)
class PickAndPlaceDemonstration(RobotDemonstration):
    """
    The HSR drives to the dining table, says what it sees on it, puts the cereal on the
    shelf layer :class:`~perception.robot.shelf_ontology.ShelfMatch` chooses after
    saying what stands on each layer, and throws the other object into the trash can.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The robot that clears the table.
    """

    ros_node_name: str = "hsr_pick_and_place_m1_demo"
    """
    Name of the node this demonstration registers.
    """

    executor_type: type[PlanExecutor] = PhysicallySimulatedPlanExecutor
    """
    The executor running the plan, which performs it in MuJoCo.
    """

    collision_avoidance: bool = True
    """
    Whether collision avoidance is added to every motion state chart of this run.
    """

    scene_joints_movable: bool = False
    """
    Whether the joints of the scene can move, see
    :attr:`RobotDemonstration.scene_joints_movable`.

    Held still, the cupboard's doors stay as wide open as :meth:`populate_scene` leaves
    them.
    """

    robot_start: HomogeneousTransformationMatrix = field(
        default_factory=lambda: HomogeneousTransformationMatrix.from_xyz_rpy(x=0, y=0)
    )
    """
    Where the HSR stands before the plan begins.
    """

    obstacle_clearance: float = 0.12
    """
    How much further than its base radius the HSR keeps away from furniture and walls,
    in meters, on its drive to the dining table, so that its parked arm passes them too.
    """

    trash_can_spot: Pose2D = field(
        default_factory=lambda: Pose2D.from_xy_yaw(x=2.4, y=4.85)
    )
    """
    Where the trash can stands: in the office, against the middle wall just south of the
    dining table, with room east of it for the robot.
    """

    cereal_placement: ObjectPlacement = field(
        default_factory=lambda: ObjectPlacement(
            annotation_type=BreakfastCereal,
            body_name=SceneBody.CEREAL,
            mesh_file=SceneFile.CEREAL,
            spot=SpotOnSurface(x=0.15, y=-0.2, yaw=np.pi),
        )
    )
    """
    The cereal on the dining table, in the frame of the table's top, whose x-axis points
    east to the open side of the room: near that edge, south of the middle, facing the
    robot that takes it from there.
    """

    chips_start: SpotOnSurface = field(
        default_factory=lambda: SpotOnSurface(x=0.15, y=0.2, yaw=np.pi)
    )
    """
    Where the chips stand on the dining table, in the frame of the table's top: near the
    east edge, north of the middle.
    """

    chips_diameter: float = 0.075
    """
    The diameter of the chips can, about that of a Pringles can, in meters.
    """

    chips_height: float = 0.23
    """
    The height of the chips can, in meters.
    """

    chips_collision_sections: int = 16
    """
    How many flat sides the prism has that stands in for the chips can in collisions.

    MuJoCo keeps a cylinder standing on a box from resting flat, so the can would tip
    over on the dining table; a prism stands still on it.
    """

    shelf_layer_views: list[ShelfLayerView] = field(
        default_factory=lambda: [
            ShelfLayerView(height=0.10, torso_state=TorsoState.LOW),
            ShelfLayerView(height=0.54, torso_state=TorsoState.LOW),
            ShelfLayerView(height=1.06, torso_state=TorsoState.MID),
            ShelfLayerView(height=1.47, torso_state=TorsoState.HIGH),
        ]
    )
    """
    The shelf layers of the cupboard, as in the IKEA cupboard of the RoboCup lab, from
    the lowest up; :meth:`populate_scene` puts the kitchen's layers at their heights.
    """

    shelf_objects: list[list[ObjectPlacement]] = field(
        default_factory=lambda: [
            [],
            [
                ObjectPlacement(
                    annotation_type=BreakfastMilk,
                    body_name=SceneBody.MILK,
                    mesh_file=SceneFile.MILK,
                    spot=SpotOnSurface(x=0.0, y=0.2),
                )
            ],
            [
                ObjectPlacement(
                    annotation_type=Bowl,
                    body_name=SceneBody.BOWL,
                    mesh_file=SceneFile.BOWL,
                    spot=SpotOnSurface(x=0.0, y=-0.2),
                ),
                ObjectPlacement(
                    annotation_type=Cup,
                    body_name=SceneBody.CUP,
                    mesh_file=SceneFile.CUP,
                    spot=SpotOnSurface(x=0.0, y=0.2),
                ),
            ],
            [
                ObjectPlacement(
                    annotation_type=Soda,
                    body_name=SceneBody.SODA,
                    mesh_file=SceneFile.SODA,
                    spot=SpotOnSurface(x=0.0, y=0.2),
                )
            ],
        ]
    )
    """
    The objects standing on each shelf layer of :attr:`shelf_layer_views` in a simulated
    run, from the lowest layer up; the real cupboard holds what it holds.
    """

    shelved_category: type[IsGraspable] = Cereal
    """
    The category of the objects on the dining table that are put on a shelf layer; the
    robot throws an object of any other category away.
    """

    table_viewing_distance: float = 0.635
    """
    How far before the edge of the dining table the robot's base stands to look at the
    table, in meters.
    """

    table_survey_height: float = 0.4
    """
    How far above the top of the dining table the robot looks for objects, in meters.
    """

    look_height_above_surface: float = 0.1
    """
    How high above a table top or shelf layer the robot looks, where the objects on it
    are, in meters.
    """

    objects_said_per_shelf: int = 3
    """
    How many of the objects on a shelf layer the robot names at most; it only counts the
    others, which still count for the choice of the shelf layer.
    """

    standing_distance: float = 0.7
    """
    How far the robot's base stands from what it reaches for in front of it, in meters.
    """

    grasp_position_threshold: float = 0.02
    """
    How close the hand comes to the grasp before the gripper closes, in meters.

    Looser than the default of :class:`PickUpAction`, which the real hand did not reach
    with the box between its fingers.
    """

    backing_away_distance: float = 0.2
    """
    How far the robot drives back from the table with the object it picked up, before it
    parks the arm, in meters, so the arm does not sweep over the objects beside it.
    """

    shelf_standing_distance: float = 0.75
    """
    How far before the front edge of the layer the robot's base stands to put the cereal
    on it, in meters: far enough that the cereal in the parked hand stays in front of
    the open doors, which physics does not let collision avoidance see it hit.
    """

    shelf_lining_up_distance: float = 1.2
    """
    How far before the front edge of the layer the robot's base lines up with the
    opening, to look at the layers and to drive in between the open doors from straight
    ahead, in meters.
    """

    trash_approach_yaw: float = np.pi
    """
    Which way the robot faces the trash can to drop the object into it, as a yaw in the
    trash can's frame: from the room's side, the only one with room for the base.
    """

    drop_clearance: float = 0.05
    """
    How far above the trash can's rim the bottom of the dropped object is when it is let
    go, in meters.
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

    @property
    def runs_in_simulation(self) -> bool:
        """
        Whether the plan is performed in a simulation rather than by the real robot.
        """
        return issubclass(self.executor_type, SimulatedPlanExecutor)

    # %% the scene

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(
            semantic_annotation_type=self.used_robot,
            odometry_T_robot_start=self.robot_start,
        )

    def is_scene_populated(self, world: World) -> bool:
        return world.is_kinematic_structure_entity_in_world_by_name(SceneBody.CEREAL)

    def populate_scene(self, world: World) -> None:
        """
        Unlike :meth:`RobotDemonstration.populate_scene`, moves the trash can to
        :attr:`trash_can_spot`, stands the cereal and the chips on the dining table,
        opens the cupboard and puts its shelf layers at :attr:`shelf_layer_views`, which
        hold :attr:`shelf_objects` in a simulated run.
        """
        self._move_trash_can(world=world)
        [dining_table] = world.get_semantic_annotations_by_type(DiningTable)
        self.cereal_placement.spawn_on_surface(surface=dining_table.root)
        self.chips_start.spawn_object(
            specification=Pringles.get_annotation_specification(
                name=SceneBody.CHIPS.value,
                root_specification=self._create_chips_specification(),
            ),
            surface=dining_table.root,
        )
        self._arrange_cupboard(world=world)
        if not self.runs_in_simulation:
            return
        layers = self.find_shelf_layers(world=world)
        for layer, placements in zip(layers, self.shelf_objects):
            for placement in placements:
                shelf_object = placement.spawn_on_surface(surface=layer.root)
                with world.modify_world():
                    layer.add_object(shelf_object)

    def _create_chips_specification(self) -> BodySpecification:
        """
        :return: The body of the chips can, free to move: it looks like a cylinder of
            :attr:`chips_diameter` and :attr:`chips_height`, and collides as a prism of
            :attr:`chips_collision_sections` sides around that cylinder.
        """
        collision_prism = Mesh.from_trimesh(
            trimesh.creation.cylinder(
                radius=self.chips_diameter / 2,
                height=self.chips_height,
                sections=self.chips_collision_sections,
            )
        )
        return BodySpecification(
            SceneBody.CHIPS.value,
            ShapeCollection([collision_prism]),
            visual_shapes=Cylinder(
                width=self.chips_diameter, height=self.chips_height
            ).as_shape_collection(),
            connection_specification=Connection6DoFSpecification(),
        )

    def _move_trash_can(self, *, world: World) -> None:
        """
        Moves the trash can of the kitchen to :attr:`trash_can_spot`.

        :param world: The scene, which holds no robot yet.
        """
        [trash_can] = world.get_semantic_annotations_by_type(TrashCan)
        with world.modify_world():
            world.remove_connection(trash_can.root.parent_connection)
            world.add_connection(
                FixedConnection(
                    parent=world.root,
                    child=trash_can.root,
                    parent_T_connection_expression=self._compute_floor_transform(
                        spot=self.trash_can_spot, body=trash_can.root
                    ),
                )
            )

    def _arrange_cupboard(self, *, world: World) -> None:
        """
        Opens the cupboard's doors wide and puts its shelf layers at the heights of
        :attr:`shelf_layer_views`, adding the layers the kitchen lacks, each with its
        supporting surface.

        :param world: The scene, which holds no robot yet.
        """
        cupboard = world.get_semantic_annotation_by_name(SceneBody.CUPBOARD)
        for door in cupboard.doors:
            # The kitchen builds its doors closed, at zero.
            limits = door.movable_joint.dof.limits
            door.movable_joint.position = max(
                limits.lower.position, limits.upper.position, key=abs
            )
        layers = self.find_shelf_layers(world=world)
        with world.modify_world():
            for layer_index in range(len(layers), len(self.shelf_layer_views)):
                added_layer = ShelfLayer.create_with_new_body_in_world(
                    world=world,
                    name=f"{SceneBody.CUPBOARD_SHELF_LAYER}_{layer_index}",
                    world_root_T_self=cupboard.root.global_pose.homogeneous_matrix,
                    scale=layers[0].scale,
                )
                cupboard.add_object(added_layer)
                layers.append(added_layer)
        cupboard_center_height = float(cupboard.root.global_pose.z)
        with world.modify_world():
            for layer, view in zip(layers, self.shelf_layer_views):
                world.remove_connection(layer.root.parent_connection)
                world.add_connection(
                    FixedConnection(
                        parent=cupboard.root,
                        child=layer.root,
                        parent_T_connection_expression=HomogeneousTransformationMatrix.from_xyz_rpy(
                            z=view.height - layer.scale.z / 2 - cupboard_center_height,
                            reference_frame=cupboard.root,
                        ),
                    )
                )
        with world.modify_world():
            for layer in layers:
                layer.calculate_supporting_surface()

    @staticmethod
    def find_shelf_layers(*, world: World) -> list[ShelfLayer]:
        """
        :param world: The kitchen.
        :return: The shelf layers of the cupboard, from the lowest up.
        """
        cupboard = world.get_semantic_annotation_by_name(SceneBody.CUPBOARD)
        return sorted(
            cupboard.get_objects_of_type(ShelfLayer),
            key=lambda layer: float(layer.root.global_pose.z),
        )

    @staticmethod
    def _compute_floor_transform(
        *, spot: Pose2D, body: Body
    ) -> HomogeneousTransformationMatrix:
        """
        :param spot: Where on the floor `body` stands, and which way it faces.
        :param body: A body with collision geometry, standing upright.
        :return: The pose of `body` in the world frame that puts the bottom of its
            collision geometry onto the floor at `spot`.
        """
        world = body._world
        body_box = body.collision.as_bounding_box_collection_in_frame(
            body
        ).bounding_box()
        return HomogeneousTransformationMatrix.from_xyz_rpy(
            x=spot.x,
            y=spot.y,
            z=-body_box.min_z,
            yaw=spot.yaw,
            reference_frame=world.root,
        )

    # %% the world and its physics

    def build_simulated_world(self) -> World:
        """
        Build the world of :meth:`RobotDemonstration.build_simulated_world` with every
        free body, such as the objects on the shelf layers, hanging from the world's
        root, the only place physics lets a body move freely.
        """
        world = super().build_simulated_world()
        free_bodies = [
            connection.child
            for connection in world.get_connections_by_type(Connection6DoF)
            if connection.parent is not world.root
        ]
        with world.modify_world():
            for free_body in free_bodies:
                world.move_branch(free_body, world.root)
        return world

    def acquire_world(self) -> World:
        """
        Obtain the world as :meth:`RobotDemonstration.acquire_world` does, in which the
        whole HSR may touch the food throughout the run, as physics never counts a
        carried object as held, so avoiding the one in the hand would push the base away
        from it, and the whole HSR may touch the kitchen's floors.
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
        Build the physics of :meth:`RobotDemonstration.build_simulation` with the
        contacts of :attr:`friction_cone` and :attr:`impedance_ratio`.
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

    # %% the plan

    def build_statechart(self, context: StatechartContext) -> Statechart:
        """
        Drive to the dining table and look at it, the first part of the plan
        :meth:`perform_plan` performs.
        """
        return self.build_sequence_statechart(
            context=context,
            steps=self.create_table_approach_steps(world=context.world),
        )

    def perform_plan(self, world: World) -> None:
        """
        Says where the robot drives, does what :meth:`RobotDemonstration.perform_plan`
        does, then says what the robot sees on the dining table, puts the cereal on the
        shelf layer the robot chooses and says why, and throws the other object into the
        trash can.
        """
        voice = self.create_voice()
        voice.say(sentence=Announcement.DRIVING_TO_DINING_TABLE.value)
        super().perform_plan(world)
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        [arm] = robot.all_arms
        survey = self.create_object_survey(world=world)
        clearing = self.survey_dining_table(world=world, survey=survey, voice=voice)
        cereal = world.get_semantic_annotation_by_name(SceneBody.CEREAL)
        chips = world.get_semantic_annotation_by_name(SceneBody.CHIPS)
        survey.record_sighting(seen_object=clearing.shelved_object, world_object=cereal)
        survey.record_sighting(
            seen_object=clearing.discarded_object, world_object=chips
        )

        cereal_taking_pose = self.compute_reaching_pose(
            target_pose=cereal.root.global_pose, distance=self.standing_distance
        )
        cereal_backing_away_pose = self.compute_reaching_pose(
            target_pose=cereal.root.global_pose,
            distance=self.standing_distance + self.backing_away_distance,
        )
        [cereal_grasp] = GraspsByCloseness(
            graspable=cereal, standing_position=cereal_taking_pose, number_of_grasps=1
        )()
        cupboard = world.get_semantic_annotation_by_name(SceneBody.CUPBOARD)
        layers = self.find_shelf_layers(world=world)
        lining_up_pose = LayerFront(
            layer=layers[0], cabinet=cupboard
        ).compute_standing_pose(distance=self.shelf_lining_up_distance)
        self.execute_steps(
            world=world,
            voice=voice,
            steps=[
                *self.create_taking_steps(
                    standing_pose=cereal_taking_pose,
                    backing_away_pose=cereal_backing_away_pose,
                    grasp=cereal_grasp,
                    arm=arm,
                    object_name=clearing.shelved_object.spoken_class_name,
                ),
                NavigateAction(planar_goal_pose=lining_up_pose),
            ],
        )

        choice = self.survey_shelf_layers(
            world=world,
            survey=survey,
            voice=voice,
            stored_category=clearing.shelved_object.category,
        )
        voice.say(
            sentence=choice.explain_choice(
                stored_spoken_name=clearing.shelved_object.spoken_class_name
            )
        )
        front = LayerFront(layer=layers[-choice.shelf_number], cabinet=cupboard)
        self.execute_steps(
            world=world,
            voice=voice,
            steps=self.create_shelving_steps(
                cereal=cereal,
                front=front,
                grasp=cereal_grasp,
                arm=arm,
                lining_up_pose=lining_up_pose,
                object_name=clearing.shelved_object.spoken_class_name,
            ),
        )
        self.execute_steps(
            world=world,
            voice=voice,
            steps=self.create_discarding_steps(
                world=world,
                arm=arm,
                object_name=clearing.discarded_object.spoken_class_name,
            ),
        )

    def create_object_survey(self, *, world: World) -> ObjectSurvey:
        """
        :param world: The world the plan is performed in.
        :return: The world model in a simulated run, else RoboKudo.
        """
        if self.runs_in_simulation:
            [robot] = world.get_semantic_annotations_by_type(self.used_robot)
            return WorldModelSurvey(robot=robot)
        return RoboKudoSurvey(
            querying=RoboKudoQuerying(ros_node=self.ros_node), world=world
        )

    def create_voice(self) -> Voice:
        """
        :return: The log in a simulated run, else the speech engine of the real HSR.
        """
        if self.runs_in_simulation:
            return LoggingVoice(ros_node=self.ros_node)
        return RobotVoice(ros_node=self.ros_node)

    def create_table_approach_steps(self, *, world: World) -> list[StatechartNode]:
        """
        :param world: The world the plan is performed in.
        :return: The steps lowering the torso, parking the arm, driving along a planned
            path to the pose :meth:`compute_table_viewing_pose` gives, and raising the
            torso to look at the dining table.
        """
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        return [
            MoveTorsoAction(torso_state=TorsoState.LOW),
            ParkArmsAction(arms=robot.all_arms),
            PathPlanningNavigateAction(
                planar_goal_pose=self.compute_table_viewing_pose(world=world),
                obstacle_clearance=self.obstacle_clearance,
            ),
            MoveTorsoAction(torso_state=TorsoState.HIGH),
            LookAtAction(
                look_target=self.find_dining_table_area(
                    world=world
                ).compute_look_target(
                    height_above_bottom=self.look_height_above_surface
                )
            ),
        ]

    def compute_table_viewing_pose(self, *, world: World) -> Pose2D:
        """
        :param world: The kitchen.
        :return: Where the robot's base stands on the floor to look at the dining table,
            in the world frame: :attr:`table_viewing_distance` before the middle of the
            table's edge its x axis points to, facing the table.
        """
        [dining_table] = world.get_semantic_annotations_by_type(DiningTable)
        table_box = dining_table.root.collision.as_bounding_box_collection_in_frame(
            dining_table.root
        ).bounding_box()
        edge_middle = Pose.from_xyz_rpy(
            x=table_box.max_x,
            y=(table_box.min_y + table_box.max_y) / 2,
            yaw=np.pi,
            reference_frame=dining_table.root,
        )
        return self.compute_reaching_pose(
            target_pose=world.transform(edge_middle, world.root),
            distance=self.table_viewing_distance,
        )

    def find_dining_table_area(self, *, world: World) -> SurveyedArea:
        """
        :param world: The kitchen.
        :return: The space above the dining table, :attr:`table_survey_height` high.
        """
        [dining_table] = world.get_semantic_annotations_by_type(DiningTable)
        return SurveyedArea.from_surface(
            surface=dining_table.root, height=self.table_survey_height
        )

    def survey_dining_table(
        self, *, world: World, survey: ObjectSurvey, voice: Voice
    ) -> TableClearing:
        """
        Says what the robot sees on the dining table and where, logs where each of those
        objects stands, and says what the robot does with them.

        :param world: The world the plan is performed in, the robot looking at the
            table.
        :param survey: What the robot sees through.
        :param voice: How the robot speaks.
        :return: What the robot does with the objects on the dining table.
        """
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        located_objects = self.find_dining_table_area(world=world).locate_from_left(
            seen_objects=survey.survey_objects(
                area=self.find_dining_table_area(world=world)
            ),
            robot=robot,
        )
        seen_objects = [
            located_object.seen_object for located_object in located_objects
        ]
        if located_objects:
            voice.say(
                sentence=f"I see "
                f"{LocatedObject.join_descriptions(located_objects=located_objects)} "
                f"on the table."
            )
        self.ros_node.get_logger().info(
            "Poses on the dining table: "
            + str(
                [
                    f"{seen_object.class_name} at "
                    f"{seen_object.pose.position.to_np()[:3].round(3).tolist()}"
                    for seen_object in seen_objects
                ]
            )
        )
        clearing = TableClearing.from_seen_objects(
            seen_objects=seen_objects, shelved_category=self.shelved_category
        )
        voice.say(sentence=clearing.describe())
        return clearing

    def survey_shelf_layers(
        self,
        *,
        world: World,
        survey: ObjectSurvey,
        voice: Voice,
        stored_category: type[IsGraspable],
    ) -> ShelfMatch:
        """
        Looks at each shelf layer from the top down and says what stands on it.

        :param world: The world the plan is performed in, the robot before the cupboard.
        :param survey: What the robot sees through.
        :param voice: How the robot speaks.
        :param stored_category: The category of the object to put on a shelf layer.
        :return: The shelf layer whose objects fit ``stored_category`` best.
        """
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        cupboard = world.get_semantic_annotation_by_name(SceneBody.CUPBOARD)
        cupboard_top = (
            cupboard.root.collision.as_bounding_box_collection_in_frame(world.root)
            .bounding_box()
            .max_z
        )
        layers = self.find_shelf_layers(world=world)
        ceilings = [
            layer.root.collision.as_bounding_box_collection_in_frame(world.root)
            .bounding_box()
            .min_z
            for layer in layers[1:]
        ] + [cupboard_top]
        matches = []
        for shelf_number, (layer, view, ceiling) in enumerate(
            reversed(list(zip(layers, self.shelf_layer_views, ceilings))), start=1
        ):
            layer_top = (
                layer.root.collision.as_bounding_box_collection_in_frame(world.root)
                .bounding_box()
                .max_z
            )
            area = SurveyedArea.from_surface(
                surface=layer.root, height=ceiling - layer_top
            )
            self.execute_steps(
                world=world,
                voice=voice,
                steps=[
                    MoveTorsoAction(torso_state=view.torso_state),
                    LookAtAction(
                        look_target=area.compute_look_target(
                            height_above_bottom=self.look_height_above_surface
                        )
                    ),
                ],
            )
            shelf_contents = ShelfContents(
                shelf_number=shelf_number,
                objects=area.locate_from_left(
                    seen_objects=survey.survey_objects(area=area), robot=robot
                ),
            )
            voice.say(
                sentence=shelf_contents.describe(
                    objects_said=self.objects_said_per_shelf
                )
            )
            matches.append(
                shelf_contents.to_shelf_match(stored_category=stored_category)
            )
        return ShelfMatch.select_best(matches=matches)

    def create_shelving_steps(
        self,
        *,
        cereal: HasRootBody,
        front: LayerFront,
        grasp: GraspCandidate,
        arm: Arm,
        lining_up_pose: Pose2D,
        object_name: str,
    ) -> list[StatechartNode | Match | str]:
        """
        :param cereal: The cereal the robot holds.
        :param front: The front of the layer the cereal is put on.
        :param grasp: The grasp the cereal is held by.
        :param arm: The arm that holds the cereal.
        :param lining_up_pose: Where the robot lines up with the cupboard's opening.
        :param object_name: The spoken name of the cereal, for saying what it puts away.
        :return: The steps driving up to the cupboard, saying what it puts away, setting
            the cereal down at the first of the :class:`PlacePosesOnShelfLayer` that
            succeeds, and backing away to ``lining_up_pose``.
        """
        return [
            NavigateAction(
                planar_goal_pose=front.compute_standing_pose(
                    distance=self.shelf_standing_distance
                )
            ),
            Announcement.PLACING_ON_SHELF.about(object_name=object_name),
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
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    def create_discarding_steps(
        self, *, world: World, arm: Arm, object_name: str
    ) -> list[StatechartNode | str]:
        """
        :param world: The world the plan is performed in.
        :param arm: The arm that carries the chips.
        :param object_name: The spoken name of the chips, for saying what it handles.
        :return: The steps taking the chips from the dining table by the grasp closest
            to where the robot stands there, driving to the trash can, saying what it
            throws away, and letting go of the chips over its opening.
        """
        chips = world.get_semantic_annotation_by_name(SceneBody.CHIPS)
        taking_pose = self.compute_reaching_pose(
            target_pose=chips.root.global_pose, distance=self.standing_distance
        )
        backing_away_pose = self.compute_reaching_pose(
            target_pose=chips.root.global_pose,
            distance=self.standing_distance + self.backing_away_distance,
        )
        [grasp] = GraspsByCloseness(
            graspable=chips, standing_position=taking_pose, number_of_grasps=1
        )()
        [trash_can] = world.get_semantic_annotations_by_type(TrashCan)
        dropping_pose = self.compute_reaching_pose(
            target_pose=world.transform(
                Pose.from_xyz_rpy(
                    yaw=self.trash_approach_yaw, reference_frame=trash_can.root
                ),
                world.root,
            ),
            distance=self.standing_distance,
        )
        return [
            *self.create_taking_steps(
                standing_pose=taking_pose,
                backing_away_pose=backing_away_pose,
                grasp=grasp,
                arm=arm,
                object_name=object_name,
            ),
            NavigateAction(planar_goal_pose=dropping_pose),
            MoveTorsoAction(torso_state=TorsoState.HIGH),
            Announcement.THROWING_AWAY.about(object_name=object_name),
            PlaceAction(
                arm=arm,
                graspable=chips,
                goal_pose=self.compute_drop_pose(trash_can=trash_can, grasp=grasp),
            ),
            ParkArmsAction(arms=[arm]),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    def create_taking_steps(
        self,
        *,
        standing_pose: Pose2D,
        backing_away_pose: Pose2D,
        grasp: GraspCandidate,
        arm: Arm,
        object_name: str,
    ) -> list[StatechartNode | str]:
        """
        :param standing_pose: Where the robot's base stands at the table.
        :param backing_away_pose: Where the robot's base drives back to with the object,
            behind ``standing_pose``.
        :param grasp: The grasp the object is taken by.
        :param arm: The arm that takes the object.
        :param object_name: The spoken name of the object, for saying what it picks up.
        :return: The steps driving to ``standing_pose``, saying what it picks up, taking
            the object with the torso low, driving back to ``backing_away_pose`` and
            parking the arm to carry it.
        """
        return [
            MoveTorsoAction(torso_state=TorsoState.LOW),
            ParkArmsAction(arms=[arm]),
            NavigateAction(planar_goal_pose=standing_pose),
            Announcement.PICKING_UP.about(object_name=object_name),
            PickUpAction(
                grasp_candidate=grasp,
                arm=arm,
                position_threshold=self.grasp_position_threshold,
            ),
            NavigateAction(planar_goal_pose=backing_away_pose),
            ParkArmsAction(arms=[arm]),
        ]

    def compute_reaching_pose(self, *, target_pose: Pose, distance: float) -> Pose2D:
        """
        :param target_pose: What the robot reaches for, in the world frame.
        :param distance: How far the base stands behind ``target_pose``, in meters.
        :return: Where the robot's base stands on the floor, ``distance`` behind
            ``target_pose`` along its x axis and facing along that axis.
        """
        return Pose2D.from_pose(
            (
                target_pose.homogeneous_matrix
                @ HomogeneousTransformationMatrix.from_xyz_rpy(x=-distance)
            ).pose
        )

    def compute_drop_pose(self, *, trash_can: TrashCan, grasp: GraspCandidate) -> Pose:
        """
        :param trash_can: The trash can the held object is dropped into.
        :param grasp: The grasp the object is held by.
        :return: Where the object is let go of, in the world frame: upright over the
            middle of the opening with its lowest point :attr:`drop_clearance` above the
            rim, and turned so that the hand holding it points along
            :attr:`trash_approach_yaw`.
        """
        world = trash_can._world
        over_the_opening = SpotOnSurface(
            x=0.0,
            y=0.0,
            yaw=GraspApproach(grasp=grasp).compute_object_yaw(
                approach_yaw=self.trash_approach_yaw
            ),
        )
        on_the_rim = over_the_opening.compute_resting_pose(
            surface=trash_can.root, body=grasp.graspable.root
        )
        return world.transform(
            (
                HomogeneousTransformationMatrix.from_xyz_rpy(
                    z=self.drop_clearance, reference_frame=trash_can.root
                )
                @ on_the_rim.homogeneous_matrix
            ).pose,
            world.root,
        )

    def execute_steps(
        self, *, world: World, steps: list[StatechartNode | Match | str], voice: Voice
    ) -> None:
        """
        Run ``steps`` one after the other against ``world``, those between two sentences
        as one statechart.

        :param world: The world the plan is performed in.
        :param steps: The steps to run, and the sentences the robot says between them.
        :param voice: How the robot speaks.
        """
        for is_sentence, group in groupby(
            steps, key=lambda step: isinstance(step, str)
        ):
            if is_sentence:
                for sentence in group:
                    voice.say(sentence=sentence)
                continue
            actions = list(group)
            self.execute_statechart(
                world,
                lambda context, actions=actions: self.build_sequence_statechart(
                    context=context, steps=actions
                ),
            )

    @staticmethod
    def build_sequence_statechart(
        *, context: StatechartContext, steps: list[StatechartNode | Match]
    ) -> Statechart:
        """
        :param context: The context the statechart runs in.
        :param steps: The steps of the statechart.
        :return: A statechart running ``steps`` one after the other.
        """
        statechart = Statechart(context=context)
        statechart.add_node(node=Sequence(nodes=steps))
        return statechart


# %% running the demonstration


def main(
    executor_type: type[PlanExecutor] = RealRobotPlanExecutor,
    collision_avoidance: bool = True,
    headless: bool = False,
) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :param collision_avoidance: Whether the statechart avoids collisions.
    :param headless: Whether the physics runs without a viewer.
    :return: The world the HSR cleared the dining table in.
    """
    return PickAndPlaceDemonstration(
        executor_type=executor_type,
        collision_avoidance=collision_avoidance,
        headless=headless,
    ).run()


if __name__ == "__main__":
    # Giskard rebuilds the plan from class paths and cannot import "__main__", so the
    # plan is built from the classes of this file imported under its module name.
    import demo_pick_and_place_m1

    demo_pick_and_place_m1.main()
