"""
Semantic annotations of the furniture, appliances, doors, handles and other things a
world contains.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import StrEnum

from typing_extensions import Iterable, Self, TYPE_CHECKING


import math

import numpy as np

from krrood.patterns.classproperty import classproperty
from krrood.symbolic_math import symbolic_math
from random_events.interval import closed
from random_events.product_algebra import SimpleEvent
from semantic_digital_twin.datastructures.alignment import AlignmentPair
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.datastructures.variables import SpatialVariables
from semantic_digital_twin.exceptions import (
    NoGraspGeometry,
    HandleWiderThanLong,
    InvalidPlaneDimensions,
    InvalidHingeActiveAxis,
    MissingSemanticAnnotationError,
    MissingMovableJointError,
)
from semantic_digital_twin.reasoning.predicates import InsideOf
from semantic_digital_twin.semantic_annotations.exceptions import (
    LandmarkPositionUnknown,
    PinchNotPerceived,
)
from semantic_digital_twin.robots.exceptions import MissingMobileBaseError
from semantic_digital_twin.robots.robot_part_mixins import HasMobileBase
from semantic_digital_twin.semantic_annotations.part_whole import (
    IsPartWholeRelationship,
)
from semantic_digital_twin.semantic_annotations.mixins import (
    HasCounterTop,
    HasCabinets,
    HasSupportingSurface,
    HasRootRegion,
    HasDrawers,
    HasDoors,
    HasHandle,
    HasHandles,
    HasCaseAsRootBody,
    HasMovableJoint,
    HasApertures,
    IsNonRigid,
    IsPerceivable,
    HasRootBody,
    IsStorageSpace,
    HasLegs,
    HasSink,
    HasShelfLayers,
    IsGraspable,
    HasRim,
    HasDrawnGraspsByDefault,
    HasSeatPlaces,
)
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.grasping.grasp_strategies import (
    GraspABar,
    GraspAcrossTheLength,
    GraspStrategy,
    PinchARim,
)
from krrood_spatial_math.spatial_types import (
    Point3,
    HomogeneousTransformationMatrix,
    Vector3,
)
from krrood_spatial_math.spatial_types import Pose, RotationMatrix
from semantic_digital_twin.world_description.cloth import (
    ClothSheet,
    Cotton,
    Fabric,
    TShirtKeypoint,
)
from semantic_digital_twin.world_description.connections import (
    FixedConnection,
)
from semantic_digital_twin.world_description.geometry import (
    VolumetricBoundingBox,
    Mesh,
    Scale,
    Color,
)
from semantic_digital_twin.world_description.shape_collection import (
    BoundingBoxCollection,
)
from semantic_digital_twin.world_description.world_entity import (
    SemanticAnnotation,
    Body,
)
from semantic_digital_twin.world_description.world_modification import (
    synchronized_attribute_modification,
)
from semantic_digital_twin.specifications.connections import ConnectionSpecification
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
    KinematicStructureEntitySpecification,
    RegionSpecification,
)
from semantic_digital_twin.specifications.semantic_annotations import (
    SemanticAnnotationWithRootSpecification,
)

if TYPE_CHECKING:
    from semantic_digital_twin.robots.robot_parts import AbstractRobot
    from semantic_digital_twin.world import World
    from semantic_digital_twin.world_description.graph_of_convex_sets.boxes import (
        PlanarGraphOfBoundingBoxes,
    )
    from semantic_digital_twin.world_description.world_entity import (
        KinematicStructureEntity,
    )


@dataclass(eq=False)
class Furniture(SemanticAnnotation, ABC):
    """
    A semantic annotation that represents a piece of furniture.
    """


@dataclass(eq=False)
class Handle(IsGraspable):
    """
    A handle is a physical entity that can be grasped by a hand or a robotic gripper to
    open or close an object.
    """

    @classproperty
    def grasp_strategy(cls) -> GraspStrategy:
        return GraspABar()

    @classmethod
    def _create_handle_geometry(
        cls, scale: Scale, thickness: float = 0.0
    ) -> SimpleEvent:
        """
        Create a box event representing the handle.

        :param scale: The scale of the handle.
        :param thickness: The thickness of the handle walls.
        """
        x_interval = closed(-scale.x + thickness, 0)
        y_interval = closed(-scale.y / 2, scale.y / 2)
        z_interval = closed(
            -scale.z / 2 + thickness,
            scale.z / 2 - thickness,
        )

        return SimpleEvent.from_data(
            {
                SpatialVariables.x.value: x_interval,
                SpatialVariables.y.value: y_interval,
                SpatialVariables.z.value: z_interval,
            }
        )

    @classmethod
    def get_default_root_kinematic_structure_entity_specification(
        cls,
        name: str | None = None,
        scale: Scale | None = None,
        connection_specification: ConnectionSpecification | None = None,
        *,
        thickness: float = 0.005,
    ) -> BodySpecification:
        """
        Build the default handle body specification, matching the hollow handle geometry
        generated by :meth:`create_with_new_body_in_world`.

        :param name: The name of bodies created from the specification.
        :param scale: The scale of the handle: depth as x, width as y and length as z.
            Defaults to ``Scale(0.05, 0.02, 0.1)``.
        :param thickness: The thickness of the handle walls.
        :param connection_specification: Connection attaching the entity to its parent.
            ``None`` defers to the annotation type's default at spawn time.
        :return: A body specification with the handle geometry.
        :raises HandleWiderThanLong: If the width of ``scale`` exceeds its length.
        """
        scale = scale or Scale(0.05, 0.02, 0.1)
        if scale.y > scale.z:
            raise HandleWiderThanLong(scale=scale)
        handle_event = cls._create_handle_geometry(scale=scale).as_composite_set()
        inner_box = cls._create_handle_geometry(
            scale=scale, thickness=thickness
        ).as_composite_set()
        handle_event -= inner_box

        return BodySpecification.from_event(
            name, handle_event, connection_specification=connection_specification
        )

    def default_grasp_candidates(self) -> list[GraspCandidate]:
        """
        The grasps at the centre of the handle's bar that close around it, one
        approaching from each of the four sides around it.

        The bar runs along the longest extent of the root's collision geometry.

        :raises NoGraspGeometry: If the root body has no collision geometry to tell
            which way the bar runs.
        """
        if not self.root.has_collision():
            raise NoGraspGeometry(self)
        mesh = self.root.combined_mesh
        bar_axis = np.argmax(mesh.extents)
        bar_direction = Vector3.from_iterable(np.eye(3)[bar_axis])
        across_bar = np.delete(np.eye(3), bar_axis, axis=0)
        return [
            GraspCandidate(
                self,
                Pose(
                    position=Point3.from_iterable(mesh.bounds.mean(axis=0)),
                    orientation=RotationMatrix.from_vectors(
                        x=approach, y=bar_direction.cross(approach)
                    ).quaternion,
                    reference_frame=self.root,
                ),
            )
            for approach in map(Vector3.from_iterable, [*across_bar, *-across_bar])
        ]


@dataclass(eq=False)
class Dishwasher(HasCaseAsRootBody, HasDoors, HasDrawers):
    """
    A dishwasher is a kitchen appliance used for cleaning dishes, utensils, and
    cookware.

    It typically has a front door that opens to reveal racks for loading dirty items and
    a control panel for selecting wash cycles.
    """

    @classproperty
    def _hole_direction_axis(cls) -> Vector3:
        return Vector3.NEGATIVE_X()


@dataclass(eq=False)
class WashingMachine(HasCaseAsRootBody, HasDoors, HasDrawers):
    """
    A washing machine is a household appliance that washes laundry in a drum.

    It typically has a front door to load the drum and a pull-out detergent drawer.
    """

    @classproperty
    def _hole_direction_axis(cls) -> Vector3:
        return Vector3.NEGATIVE_X()


@dataclass(eq=False)
class Aperture(HasRootRegion):
    """
    An opening in a physical entity.

    An example is like a hole in a wall that can be used to enter a room.
    """

    @classmethod
    def create_with_new_region_in_world_from_body(
        cls,
        name: str,
        world: World,
        body: Body,
        parent_T_self: HomogeneousTransformationMatrix | None = None,
    ) -> Self:
        world.update_forward_kinematics()
        body_scale = (
            body.collision.as_bounding_box_collection_in_frame(body)
            .bounding_box()
            .scale
        )
        return cls.create_with_new_region_in_world(
            name, world, parent_T_self, scale=body_scale
        )

    def _mount_strategy(
        self,
        main_has_root_body_annotation: HasRootBody,
        relationship: IsPartWholeRelationship,
    ) -> None:
        """
        Cut this aperture out of the whole's geometry when the relationship calls for
        it, then mount as a kinematic child.

        An aperture mounted into a field that does not remove geometry marks a passage
        rather than a hole, so the whole keeps its material.
        """
        if relationship.removes_part_geometry_from_whole:
            self._remove_aperture_geometry_from_parent(main_has_root_body_annotation)
        super()._mount_strategy(main_has_root_body_annotation, relationship)

    def _remove_aperture_geometry_from_parent(self, parent: HasRootBody):
        """
        Remove the geometry of the aperture from the parent body's collision and visual
        geometry.

        :param parent: The parent from which the aperture geometry is removed.
        """
        world = parent._world
        world.update_forward_kinematics()
        hole_event = self.root.area.as_bounding_box_collection_in_frame(
            parent.root
        ).event
        wall_event = parent.root.collision.as_bounding_box_collection_in_frame(
            parent.root
        ).event
        new_wall_event = wall_event - hole_event
        new_bounding_box_collection = BoundingBoxCollection.from_event(
            VolumetricBoundingBox, parent.root, new_wall_event
        ).as_shapes()

        parent.root.collision = new_bounding_box_collection
        parent.root.visual = new_bounding_box_collection

    @classmethod
    def get_default_root_kinematic_structure_entity_specification(
        cls,
        name: str | None = None,
        scale: Scale | None = None,
        connection_specification: ConnectionSpecification | None = None,
    ) -> RegionSpecification:
        """
        Build the default region specification whose ``area`` geometry matches what
        :meth:`create_with_new_region_in_world` generates from ``scale``.

        :param name: The name of regions created from the specification.
        :param scale: The scale used to generate the region area geometry. Defaults to
            ``Scale()``.
        :param connection_specification: Connection attaching the entity to its parent.
            ``None`` defers to the annotation type's default at spawn time.
        :return: A region specification with a single box area derived from ``scale``.
        """
        scale = scale or Scale()
        return RegionSpecification.from_event(
            name,
            scale.to_simple_event().as_composite_set(),
            connection_specification=connection_specification,
        )


@dataclass(eq=False)
class EntryWay(Aperture):
    """
    The passage a door covers.

    It is coextensive with the door leaf, so mounting it on its door leaves the door's
    geometry intact; mounting it on a :class:`Wall` cuts the doorway out of the wall.
    """

    @classmethod
    def get_default_root_kinematic_structure_entity_specification(
        cls,
        name: str | None = None,
        scale: Scale | None = None,
        connection_specification: ConnectionSpecification | None = None,
        *,
        color: Color | None = None,
    ) -> RegionSpecification:
        """
        Build the default entry way region specification: a box coextensive with the
        door leaf, translucent so the passage is visible without occluding the door.

        :param name: The name of regions created from the specification.
        :param scale: The scale of the passage. Defaults to ``Scale()``.
        :param connection_specification: Connection attaching the entity to its parent.
            ``None`` defers to the annotation type's default at spawn time.
        :param color: The colour of the passage. Defaults to translucent white.
        :return: A region specification with the passage geometry.
        """
        return RegionSpecification.box(
            name,
            scale or Scale(),
            color=color or Color.from_rgba(red=1.0, green=1.0, blue=1.0, opacity=0.2),
            connection_specification=connection_specification,
        )


@dataclass(eq=False)
class Door(HasHandle, HasMovableJoint):
    """
    A door is a physical entity that has covers an opening, has a movable body and a
    handle.
    """

    entry_way: EntryWay | None = field(
        default=None, metadata=IsPartWholeRelationship().as_dict()
    )
    """
    The entry way of the door: the passage the door covers.

    It is coextensive with the door leaf, so mounting it leaves the door's geometry
    intact; mounting the same entry way on a :class:`Wall` cuts the doorway out of it.
    """

    @classproperty
    def default_scale(cls) -> Scale:
        """
        The scale the door's geometry and its entry way are built from when the caller
        supplies none.
        """
        return Scale(0.03, 1, 2)

    @classmethod
    def get_annotation_specification(
        cls,
        name: str,
        root_specification: KinematicStructureEntitySpecification,
        *,
        parent_connection_specification: ConnectionSpecification | None = None,
        annotation_kwargs: dict | None = None,
        part_specifications: dict | None = None,
    ) -> SemanticAnnotationWithRootSpecification[Self]:
        """
        Extend the door specification with its entry way, declared as a nested part so a
        door always carries the passage it covers.

        The entry way is coextensive with the door leaf, so it is sized from the root
        specification's own geometry rather than from a separately supplied scale. A
        caller-supplied ``entry_way`` entry replaces the default one.

        :param name: The name of the annotation and its root entity.
        :param root_specification: The specification of the door's root body.
        :param parent_connection_specification: Connection attaching the root to its
            parent.
        :param annotation_kwargs: Inert keyword arguments for the annotation
            constructor.
        :param part_specifications: Nested annotation parts keyed by part-whole
            relationship field name.
        :return: The annotation specification.
        """
        entry_way_specification = EntryWay.get_annotation_specification(
            f"{name}_entry_way",
            EntryWay.get_default_root_kinematic_structure_entity_specification(
                scale=root_specification.scale
            ),
        )
        return super().get_annotation_specification(
            name,
            root_specification,
            parent_connection_specification=parent_connection_specification,
            annotation_kwargs=annotation_kwargs,
            part_specifications={
                "entry_way": entry_way_specification,
                **(part_specifications if part_specifications is not None else {}),
            },
        )

    @classmethod
    def get_default_root_kinematic_structure_entity_specification(
        cls,
        name: str | None = None,
        scale: Scale | None = None,
        connection_specification: ConnectionSpecification | None = None,
    ) -> BodySpecification:
        """
        Build the default door body specification.

        The door geometry is the base solid box; the ``EntryWay`` is a nested part
        specification and is not part of the door's own geometry.

        :param name: The name of bodies created from the specification.
        :param scale: The scale of the door. ``scale.x`` must be the smallest dimension.
            Defaults to :attr:`default_scale`.
        :param connection_specification: Connection attaching the entity to its parent.
            ``None`` defers to the annotation type's default at spawn time.
        :return: A body specification with the door box geometry.
        """
        scale = scale or cls.default_scale
        if not (scale.x < scale.y and scale.x < scale.z):
            raise InvalidPlaneDimensions(scale, clazz=Door)
        return super().get_default_root_kinematic_structure_entity_specification(
            name, scale, connection_specification
        )

    def calculate_self_T_movable_joint(
        self, axis: Vector3
    ) -> HomogeneousTransformationMatrix:
        """
        Calculate where the door's hinge sits: on the edge opposite its handle.

        :param axis: The axis the door swings about, in the door frame, along one of the
            frame's axes in either direction.
        :return: The pose of the hinge in the door frame.
        """
        if self.handle is None:
            raise MissingSemanticAnnotationError(self.__class__, Handle)

        connection = self.handle.root.parent_connection
        door_P_handle = connection.origin_expression.position
        scale = self.root.collision.scale

        # The axis' sign only decides which way the door swings, not which edge it
        # swings about.
        match [abs(component) for component in axis.to_np().tolist()]:
            case [0, 1, 0, 0]:
                sign = (
                    symbolic_math.sign(-1 * door_P_handle.z)
                    if door_P_handle.z != 0
                    else 1
                )
                offset = sign * (scale.z / 2)
                door_T_hinge = HomogeneousTransformationMatrix.from_xyz_rpy(z=offset)

            case [0, 0, 1, 0]:
                sign = (
                    symbolic_math.sign(-1 * door_P_handle.y)
                    if door_P_handle.y != 0
                    else 1
                )
                offset = sign * (scale.y / 2)
                door_T_hinge = HomogeneousTransformationMatrix.from_xyz_rpy(y=offset)
            case [1, 0, 0, 0]:
                sign = (
                    symbolic_math.sign(-1 * door_P_handle.x)
                    if door_P_handle.x != 0
                    else 1
                )
                offset = sign * (scale.x / 2)
                door_T_hinge = HomogeneousTransformationMatrix.from_xyz_rpy(x=offset)

            case _:
                raise InvalidHingeActiveAxis(axis=axis)

        return door_T_hinge


@dataclass(eq=False)
class DoubleDoor(SemanticAnnotation):
    """
    A semantic annotation that represents a double door with left and right doors.
    """

    door_0: Door = field(kw_only=True)
    door_1: Door = field(kw_only=True)

    def calculate_left_right_door_from_view_point(
        self, world_T_view_point: HomogeneousTransformationMatrix
    ) -> tuple[Door, Door]:
        """
        Calculate which door is the left and which is the right door based on a given
        view point.

        :param world_T_view_point: The transformation matrix of the view point.
        :return: A tuple containing the left and right door. the first door is the left
            door, the second door is the right door.
        """
        world_T_door_0 = self.door_0.root.global_transform
        view_point_T_door_0 = world_T_view_point.inverse() @ world_T_door_0
        world_T_door_1 = self.door_1.root.global_transform
        view_point_T_door_1 = world_T_view_point.inverse() @ world_T_door_1
        if view_point_T_door_0.y > view_point_T_door_1.y:
            return self.door_0, self.door_1
        else:
            return self.door_1, self.door_0


@dataclass(eq=False)
class Drawer(Furniture, HasCaseAsRootBody, HasHandle, HasMovableJoint):
    @classproperty
    def _hole_direction_axis(cls) -> Vector3:
        return Vector3.Z()

    def calculate_self_T_movable_joint(
        self, axis: Vector3
    ) -> HomogeneousTransformationMatrix:
        """
        A drawer slides, which moves it the same wherever its rails sit, so they sit at
        its origin.

        :param axis: The axis the drawer slides along, in the drawer frame.
        :return: The identity: the rails' frame is the drawer's frame.
        """
        return HomogeneousTransformationMatrix()


@dataclass(eq=False)
class Elevator(HasCaseAsRootBody, HasDoors, HasMovableJoint):
    """
    An elevator in the world, consists of three walls a floor, double doors for entering and a prismatic drive that moves
    the elevator to other floors.
    """

    @classproperty
    def _hole_direction_axis(cls) -> Vector3:
        return Vector3.NEGATIVE_X()

    def calculate_self_T_movable_joint(
        self, axis: Vector3
    ) -> HomogeneousTransformationMatrix:
        """
        An elevator's drive slides it, which moves it the same wherever the drive sits,
        so it sits at the cabin's origin.

        :param axis: The axis the cabin travels along, in the cabin frame.
        :return: The identity: the drive's frame is the cabin's frame.
        """
        return HomogeneousTransformationMatrix()

    def open(self):
        """
        Opens the elevator doors
        """
        for door in self.doors:
            if door.movable_joint is None:
                raise MissingMovableJointError(door)
            door.movable_joint.position = door.movable_joint.dof.limits.upper.position

    def close(self):
        """
        Closes the elevator doors
        """
        for door in self.doors:
            if door.movable_joint is None:
                raise MissingMovableJointError(door)
            door.movable_joint.position = door.movable_joint.dof.limits.lower.position

    def drive_position_for_floor(self, floor: Level) -> float:
        """
        The drive position at which the elevator serves the given floor.

        The half height accounts for the case body's origin sitting at its ground rather
        than at its centre.

        :param floor: The floor the elevator should serve.
        :return: The position to drive the elevator's joint to.
        """
        return float(floor.floor_plane[0].z)

    def drive_to_floor(self, floor: Level):
        """
        Drives the elevator to the floor given
        """
        if self.movable_joint is None:
            raise MissingMovableJointError(self)
        self.movable_joint.position = self.drive_position_for_floor(floor)


############################### subclasses to Furniture


@dataclass(eq=False)
class ShelfLayer(HasSupportingSurface):
    """
    A horizontal surface used for storing objects, typically found inside cabinets or on
    walls.
    """

    _synonyms = {"level", "board"}


@dataclass(eq=False)
class Table(Furniture, HasSupportingSurface):
    """
    A semantic annotation that represents a table.
    """


@dataclass(eq=False)
class CounterTop(Furniture, HasSupportingSurface, HasSink):
    """
    A semantic annotation that represents a counter top.
    """

    _synonyms = {"countertop"}


@dataclass(eq=False)
class KitchenIsland(Furniture, HasRootBody, HasCabinets, HasCounterTop, HasDoors):
    """
    A run of kitchen cabinets standing free of the walls, under one counter top.
    """

    _synonyms = {"kitchen_island", "island"}


@dataclass(eq=False)
class Cabinet(Furniture, HasCaseAsRootBody, HasDoors, HasDrawers):
    @classproperty
    def _hole_direction_axis(cls) -> Vector3:
        return Vector3.NEGATIVE_X()


@dataclass(eq=False)
class Fridge(Cabinet): ...


@dataclass(eq=False)
class TumbleDryer(HasCaseAsRootBody, HasDoors, HasDrawers):
    """
    A tumble dryer is a household appliance that dries laundry in a rotating drum.

    It typically has a front door to load the drum and a pull-out water tank.
    """

    @classproperty
    def _hole_direction_axis(cls) -> Vector3:
        return Vector3.NEGATIVE_X()


@dataclass(eq=False)
class Oven(HasRootBody, HasDoors): ...


@dataclass(eq=False)
class Dresser(Cabinet): ...


@dataclass(eq=False)
class Cupboard(Cabinet): ...


@dataclass(eq=False)
class Wardrobe(Cabinet): ...


@dataclass(eq=False)
class Floor(HasSupportingSurface):
    """
    A floor that robots and furniture stand on.
    """

    def navigable_space(
        self, *, robot: AbstractRobot, margin: float
    ) -> PlanarGraphOfBoundingBoxes:
        """
        :param robot: A robot with a mobile base, standing on this floor.
        :param margin: How far, beyond its radius, the base is to keep from obstacles.
        :return: The free space above this floor that the robot's base can stand in,
            kept clear of every obstacle up to the robot's height by the base's radius
            and ``margin``.
        :raises MissingMobileBaseError: If the robot has no mobile base.
        """
        if not isinstance(robot, HasMobileBase):
            raise MissingMobileBaseError(robot_part=robot)
        return self.planar_free_space(
            max_height=robot.as_bounding_box_collection_in_frame(robot.root)
            .bounding_box()
            .scale.z,
            bloat_obstacles=robot.mobile_base.base_radius + margin,
        )

    @classmethod
    def create_with_new_body_from_polytope_in_world(
        cls,
        name: str,
        world: World,
        floor_polytope: list[Point3],
        world_root_T_self: HomogeneousTransformationMatrix | None = None,
    ) -> Self:
        """
        Create a Floor semantic annotation with a new body defined by the given list of
        Point3.

        :param name: The name of the floor body.
        :param floor_polytope: A list of 3D points defining the floor poly
        """
        return cls.get_annotation_specification(
            name,
            BodySpecification.from_3d_points(name, floor_polytope),
        ).spawn(world, parent_T_self=world_root_T_self)

    @classmethod
    def get_default_root_kinematic_structure_entity_specification(
        cls,
        name: str | None = None,
        scale: Scale | None = None,
        connection_specification: ConnectionSpecification | None = None,
    ) -> BodySpecification:
        """
        Build the default floor body specification, matching the convex-hull polytope
        geometry generated by :meth:`create_with_new_body_in_world` (which derives
        points from the scale bounding box).

        :param name: The name of bodies created from the specification.
        :param scale: The scale defining the floor polytope. Defaults to ``Scale()``.
        :param connection_specification: Connection attaching the entity to its parent.
            ``None`` defers to the annotation type's default at spawn time.
        :return: A body specification with the floor polytope mesh.
        """
        scale = scale or Scale()
        return BodySpecification.from_3d_points(
            name,
            scale.to_bounding_box().get_points(),
            connection_specification=connection_specification,
        )


@dataclass(eq=False)
class Room(SemanticAnnotation):
    """
    A closed area with a specific purpose.
    """

    floor: Floor = field(kw_only=True)
    """
    The room's floor.
    """


@dataclass(eq=False)
class Kitchen(Room): ...


@dataclass(eq=False)
class Bedroom(Room): ...


@dataclass(eq=False)
class Bathroom(Room): ...


@dataclass(eq=False, kw_only=True)
class Laundryroom(Room):
    """
    A room for washing, drying and ironing laundry.
    """


@dataclass(eq=False)
class LivingRoom(Room): ...


@dataclass(eq=False)
class Level(HasRootRegion):
    """
    A level of a building
    """

    @property
    def floor_plane(self) -> tuple[Point3, Point3]:
        """
        The floor plane of a level, expressed as two points

        :return: The floor plane of the level
        """
        min_point_global = self._world.transform(
            self.root.area.min_point, self._world.root
        )
        max_point_global = self._world.transform(
            self.root.area.max_point, self._world.root
        )
        min_z = min_point_global.z
        return min_point_global, Point3(
            max_point_global.x,
            max_point_global.y,
            min_z,
            reference_frame=self._world.root,
        )


@dataclass(eq=False)
class GroundFloor(Level): ...


@dataclass(eq=False)
class FirstFloor(Level): ...


@dataclass(eq=False)
class SecondFloor(Level): ...


@dataclass(eq=False)
class Wall(HasApertures):
    """
    A wall is a physical entity that separates two spaces and can contain apertures.

    Doors are a computed property.
    """

    _synonyms = {"walls"}

    @property
    def doors(self) -> Iterable[Door]:
        return [
            door
            for door in self._world.get_semantic_annotations_by_type(Door)
            if door.entry_way
            and InsideOf(
                body=door.entry_way.root, other=self.root, minimum_containment_ratio=0.1
            )()
        ]

    @classmethod
    def _create_wall_event(cls, scale: Scale) -> SimpleEvent:
        """
        Return the collision shapes for the wall.

        A wall event is created based on the scale of the wall, and doors are removed
        from the wall event. The resulting bounding box collection is converted to
        shapes.
        """
        x_interval = closed(-scale.x / 2, scale.x / 2)
        y_interval = closed(-scale.y / 2, scale.y / 2)
        z_interval = closed(0, scale.z)

        return SimpleEvent.from_data(
            {
                SpatialVariables.x.value: x_interval,
                SpatialVariables.y.value: y_interval,
                SpatialVariables.z.value: z_interval,
            }
        )

    @classmethod
    def get_default_root_kinematic_structure_entity_specification(
        cls,
        name: str | None = None,
        scale: Scale | None = None,
        connection_specification: ConnectionSpecification | None = None,
    ) -> BodySpecification:
        """
        Build the default wall body specification, matching the geometry generated by
        :meth:`create_with_new_body_in_world` (a box whose z runs ``0..scale.z``).

        :param name: The name of bodies created from the specification.
        :param scale: The scale of the wall. ``scale.x`` must be the smallest dimension.
            Defaults to ``Scale()``.
        :param connection_specification: Connection attaching the entity to its parent.
            ``None`` defers to the annotation type's default at spawn time.
        :return: A body specification with the wall box geometry.
        """
        scale = scale or Scale()
        if not (scale.x < scale.y and scale.x < scale.z):
            raise InvalidPlaneDimensions(scale, clazz=Wall)
        return BodySpecification.from_event(
            name,
            cls._create_wall_event(scale).as_composite_set(),
            connection_specification=connection_specification,
        )

    def bloated_bounding_box_collection(
        self,
        origin: HomogeneousTransformationMatrix,
        bloat_amount: float,
        obstacle_height_clearance: float = 0.01,
    ) -> BoundingBoxCollection[VolumetricBoundingBox, Point3]:
        """
        Bloat this wall's bounding boxes along their thinner dimension only -- the
        side that faces the room -- rather than symmetrically in x and y.

        :param origin: The origin to express the bounding boxes relative to.
        :param bloat_amount: The amount to bloat by.
        :param obstacle_height_clearance: The amount to bloat by in z, regardless of
            ``bloat_amount``.
        :return: The bloated bounding boxes.
        """
        return BoundingBoxCollection(
            [
                (
                    bounding_box.bloat(bloat_amount, 0, obstacle_height_clearance)
                    if bounding_box.width > bounding_box.depth
                    else bounding_box.bloat(0, bloat_amount, obstacle_height_clearance)
                )
                for bounding_box in self.as_bounding_box_collection_at_origin(origin)
            ],
            origin.reference_frame,
        )


@dataclass(eq=False)
class Container(IsGraspable):
    """
    An object that holds contents and has an opening they go in and out through.
    """


@dataclass(eq=False)
class Cookware(IsGraspable):
    """
    An object used to cook with.
    """


@dataclass(eq=False)
class Tableware(IsGraspable):
    """
    An object a table is set with for a meal.
    """


@dataclass(eq=False)
class Bottle(Container):
    """
    Abstract class for bottles.
    """


@dataclass(eq=False)
class Statue(IsGraspable):
    """
    A sculpture small enough to be picked up.
    """


@dataclass(eq=False)
class SoapBottle(Bottle):
    """
    A soap bottle.
    """


@dataclass(eq=False)
class WineBottle(Bottle):
    """
    A wine bottle.
    """


@dataclass(eq=False)
class MustardBottle(Bottle):
    """
    A mustard bottle.
    """


@dataclass(eq=False)
class DrinkingContainer(Container, Tableware): ...


@dataclass(eq=False)
class Cup(HasHandle, HasRim, DrinkingContainer, IsPerceivable):
    """
    A cup.
    """


@dataclass(eq=False)
class Mug(HasHandle, HasRim, DrinkingContainer):
    """
    A mug, held by its handle.
    """


@dataclass(eq=False)
class CookingContainer(Container, Cookware): ...


@dataclass(eq=False)
class Lid(Cookware): ...


@dataclass(eq=False)
class Pan(CookingContainer):
    """
    A pan.
    """


@dataclass(eq=False)
class PanLid(Lid):
    """
    A pan lid.
    """


@dataclass(eq=False)
class Pot(CookingContainer, HasHandles):
    """
    A pot.
    """


@dataclass(eq=False)
class PotLid(Lid):
    """
    A pot lid.
    """


@dataclass(eq=False)
class Plate(HasSupportingSurface, Tableware):
    """
    A plate.
    """


@dataclass(eq=False)
class Rim(HasDrawnGraspsByDefault):
    """
    The upper edge of an open container's wall, which a gripper pinches from above.
    """

    @classproperty
    def grasp_strategy(cls) -> GraspStrategy:
        return PinchARim()


@dataclass(eq=False)
class Bowl(HasRim, HasSupportingSurface, Container, Tableware, IsPerceivable):
    """
    A bowl, grasped by pinching the wall of its rim: it offers nothing to grip at its
    own origin, which is inside it.
    """


# Food Items
@dataclass(eq=False)
class Food(IsGraspable):
    """
    A Group class for Food.
    """


@dataclass(eq=False)
class TunaCan(Food):
    """
    A tuna can.
    """


@dataclass(eq=False)
class Bread(Food):
    """
    Bread.
    """

    _synonyms = {
        "bumpybread",
        "whitebread",
        "loafbread",
        "honeybread",
        "grainbread",
    }


@dataclass(eq=False)
class CheezeIt(Food, IsPerceivable):
    """
    Some type of cracker.
    """


@dataclass(eq=False)
class Pringles(Food):
    """
    Pringles chips.
    """


@dataclass(eq=False)
class GelatinBox(Food):
    """
    Gelatin box.
    """


@dataclass(eq=False)
class TomatoSoup(Food):
    """
    Tomato soup.
    """


@dataclass(eq=False)
class Candy(Food, IsPerceivable):
    """
    A candy.
    """

    ...


@dataclass(eq=False)
class Noodles(Food, IsPerceivable):
    """
    A container of noodles.
    """

    ...


@dataclass(eq=False)
class Cereal(Food, IsPerceivable):
    """
    A container of cereal.
    """

    ...


@dataclass(eq=False)
class Milk(Food, IsPerceivable):
    """
    A container of milk.
    """


@dataclass(eq=False)
class SaltContainer(Container, IsPerceivable):
    """
    A container of salt.
    """


@dataclass(eq=False)
class Produce(Food):
    """
    In American English, produce generally refers to fresh fruits and vegetables
    intended to be eaten by humans.
    """

    pass


@dataclass(eq=False)
class Fruit(Produce):
    """
    Fruit.
    """


@dataclass(eq=False)
class Vegetable(Produce):
    """
    Vegetable.
    """


@dataclass(eq=False)
class Tomato(Fruit):
    """
    A tomato.
    """


@dataclass(eq=False)
class Lettuce(Vegetable):
    """
    Lettuce.
    """


@dataclass(eq=False)
class Carrot(Vegetable):
    """
    A carrot.
    """


@dataclass(eq=False)
class Apple(Fruit):
    """
    An apple.
    """


@dataclass(eq=False)
class Banana(Fruit):
    """
    A banana.
    """


@dataclass(eq=False)
class Orange(Fruit):
    """
    An orange.
    """


@dataclass(eq=False)
class Salt(Food):
    """
    A pack or container of salt (e.g., salt shaker or salt can).
    """


@dataclass(eq=False)
class CoffeeTable(Table):
    """
    A coffee table.
    """


@dataclass(eq=False)
class DiningTable(Table, HasLegs):
    """
    A dining table.
    """


@dataclass(eq=False)
class SideTable(Table):
    """
    A side table.
    """

    _synonyms = {"bedside"}


@dataclass(eq=False)
class Desk(Table, HasLegs):
    """
    A desk.
    """


@dataclass(eq=False)
class Chair(Furniture, HasSeatPlaces):
    """
    Abstract class for chairs.
    """


@dataclass(eq=False)
class OfficeChair(Chair):
    """
    An office chair.
    """


@dataclass(eq=False)
class Armchair(Chair):
    """
    An armchair.
    """


@dataclass(eq=False)
class TrashCan(HasCaseAsRootBody, Furniture):
    """
    Abstract class for Trash Can.
    """

    @classproperty
    def _hole_direction_axis(cls) -> Vector3:
        return Vector3.Z()


@dataclass(eq=False)
class Shelf(Cabinet, HasShelfLayers):
    """
    A shelving unit whose storage surfaces are modelled as explicit shelf layers.

    Each layer is a separate :class:`ShelfLayer` annotation, so objects can be placed on
    and reasoned about per layer.
    """


@dataclass(eq=False)
class Bed(Furniture):
    """
    A bed.
    """


@dataclass(eq=False)
class Sofa(Furniture, HasSupportingSurface, HasSeatPlaces):
    """
    A sofa.
    """


@dataclass(eq=False)
class Sink(HasRootBody):
    """
    A sink.
    """


@dataclass(eq=False)
class Kettle(CookingContainer): ...


@dataclass(eq=False)
class Decor(HasRootBody): ...


@dataclass(eq=False)
class WallDecor(Decor):
    """
    Wall decorations.
    """


@dataclass(eq=False, kw_only=True)
class Cloth(IsNonRigid, IsGraspable):
    """
    A piece of cloth, taken hold of by a pinch from above where perception last found
    one, since its shape changes with every touch.
    """

    pinch_pose: Pose | None = field(default=None, hash=False)
    """
    Where perception last found to pinch the cloth, on its surface, approached along the
    pose's x-axis and closed along its y-axis, or ``None`` before it found one.
    """

    pinch_depth: float = 0.02
    """
    How far past :attr:`pinch_pose`, along its approach, the fingers close, in metres.
    """

    @synchronized_attribute_modification
    def update_pinch_pose(self, *, pinch_pose: Pose | None) -> None:
        """
        Record where perception last found to pinch the cloth.

        :param pinch_pose: The pinch, or ``None`` if perception found none.
        """
        self.pinch_pose = pinch_pose

    def pinch_grasp(self, *, turned_about_approach: bool = False) -> GraspCandidate:
        """
        :param turned_about_approach: Whether the grasp is turned half a turn about its
            approach, closing along the same line from the other side, which a gripper
            with two equal fingers takes alike.
        :return: The grasp at :attr:`pinch_pose`, moved :attr:`pinch_depth` along its
            approach.
        :raises PinchNotPerceived: If perception has not found where to pinch the cloth.
        """
        if self.pinch_pose is None:
            raise PinchNotPerceived(cloth=self)
        world = self._world
        world_T_pinch = world.transform(
            self.pinch_pose, world.root
        ).homogeneous_matrix @ HomogeneousTransformationMatrix.from_xyz_rpy(
            roll=math.pi if turned_about_approach else 0.0
        )
        return self.pinch_at(surface_pose=world_T_pinch.pose)

    def pinch_at(self, *, surface_pose: Pose) -> GraspCandidate:
        """
        :param surface_pose: Where to pinch the cloth, on its surface, approached along
            the pose's x-axis and closed along its y-axis.
        :return: The grasp at `surface_pose`, moved :attr:`pinch_depth` along its
            approach.
        """
        world = self._world
        world_T_grasp = world.transform(
            surface_pose, world.root
        ).homogeneous_matrix @ HomogeneousTransformationMatrix.from_xyz_rpy(
            x=self.pinch_depth
        )
        return GraspCandidate(self, world.transform(world_T_grasp.pose, self.root))

    def default_grasp_candidates(self) -> list[GraspCandidate]:
        """
        :meth:`IsGraspable.default_grasp_candidates` of a cloth, whose shape no
        grasp could be placed on without perception.

        :return: The :meth:`pinch_grasp`, then the same turned half a turn about its
            approach; none before perception found where to pinch the cloth.
        """
        if self.pinch_pose is None:
            return []
        return [
            self.pinch_grasp(turned_about_approach=turned_about_approach)
            for turned_about_approach in [False, True]
        ]


@dataclass(eq=False)
class Poster(WallDecor):
    """
    A poster.
    """


@dataclass(eq=False)
class WallPanel(HasRootBody):
    """
    A wall panel.
    """


@dataclass(eq=False)
class Potato(Vegetable): ...


@dataclass(eq=False)
class GarbageBin(HasRootBody):
    """
    A garbage bin.
    """


@dataclass(eq=False)
class Drone(HasRootBody): ...


@dataclass(eq=False)
class ProcthorBox(HasRootBody): ...


@dataclass(eq=False)
class Houseplant(HasRootBody):
    """
    A houseplant.
    """


@dataclass(eq=False)
class SprayBottle(Bottle):
    """
    A spray bottle.
    """


@dataclass(eq=False)
class Vase(Container):
    """
    A vase.
    """


@dataclass(eq=False)
class Book(IsGraspable):
    """
    A book.
    """

    book_front: BookFront | None = None


@dataclass(eq=False)
class BookFront(HasRootBody): ...


@dataclass(eq=False)
class SaltPepperShaker(SaltContainer):
    """
    A salt and pepper shaker.
    """


@dataclass(eq=False)
class Cutlery(HasHandle, Tableware):
    """
    A piece of cutlery, lying flat, grasped from above and across its length.
    """

    def default_grasp_candidates(self) -> list[GraspCandidate]:
        """
        :return: The grasp from above that closes across the piece, which lies flat.
        :raises NoGraspGeometry: If the root body has no collision geometry to tell
            which way the piece lies.
        """
        if not self.root.has_collision():
            raise NoGraspGeometry(self)
        bounding_box = self.root.collision.as_bounding_box_collection_in_frame(
            self.root
        ).bounding_box()
        along_x = bounding_box.x_interval.upper - bounding_box.x_interval.lower
        along_y = bounding_box.y_interval.upper - bounding_box.y_interval.lower
        finger_axis = Vector3.NEGATIVE_Y() if along_x >= along_y else Vector3.X()
        return [
            GraspCandidate(
                self,
                Pose(
                    orientation=RotationMatrix.from_vectors(
                        x=Vector3.NEGATIVE_Z(), y=finger_axis
                    ).quaternion,
                    reference_frame=self.root,
                ),
            )
        ]

    @classproperty
    def grasp_strategy(cls) -> GraspStrategy:
        return GraspAcrossTheLength()


@dataclass(eq=False)
class Fork(Cutlery):
    """
    A fork.
    """


@dataclass(eq=False)
class Knife(Cutlery):
    """
    A butter knife.
    """


@dataclass(eq=False)
class Spoon(Cutlery, IsPerceivable): ...


@dataclass(eq=False)
class Pencil(IsGraspable):
    """
    A pencil.
    """


@dataclass(eq=False)
class Pen(IsGraspable):
    """
    A pen.
    """


@dataclass(eq=False)
class DishwasherTab(IsGraspable):
    """
    A Dishwashertab.
    """


@dataclass(eq=False)
class ShapeSortingPiece(IsGraspable):
    """
    A loose piece of a shape-sorting toy, which drops through the hole of its
    own outline.
    """

    grasp_height: float = field(kw_only=True)
    """
    How far above its bottom face the piece is gripped.

    Gripped low, the piece hangs as little as possible below the fingers when it is let
    go of over its hole; how low depends on how far the closing fingers reach past the
    point they are brought to.
    """

    def default_grasp_candidates(self) -> list[GraspCandidate]:
        """
        :return: The grasp from above, on the piece's vertical axis at
            :attr:`grasp_height`, closing along the piece's own x.
        :raises NoGraspGeometry: If the root body has no collision geometry to find the
            bottom face in.
        """
        if not self.root.has_collision():
            raise NoGraspGeometry(self)
        bottom_face = (
            self.root.collision.as_bounding_box_collection_in_frame(self.root)
            .bounding_box()
            .min_z
        )
        return [
            GraspCandidate(
                self,
                Pose(
                    position=Point3(
                        0.0,
                        0.0,
                        bottom_face + self.grasp_height,
                        reference_frame=self.root,
                    ),
                    orientation=RotationMatrix.from_vectors(
                        x=Vector3.NEGATIVE_Z(), y=Vector3.X()
                    ).quaternion,
                    reference_frame=self.root,
                ),
            )
        ]


@dataclass(eq=False)
class Baseball(IsGraspable):
    """
    A baseball.
    """


@dataclass(eq=False)
class BottleCap(HasMovableJoint):
    """
    A cap that closes a bottle, typically mounted on a screw joint.
    """

    def calculate_self_T_movable_joint(
        self, axis: Vector3
    ) -> HomogeneousTransformationMatrix:
        """
        A cap screws about its own centre line, so its thread sits at its origin.

        :param axis: The thread axis, in the cap frame.
        :return: The identity: the thread's frame is the cap's frame.
        """
        return HomogeneousTransformationMatrix()


@dataclass(eq=False)
class Agent(HasRootBody):
    """
    Represents an entity in the world that can act, move, or be controlled.

    Agents are dynamic bodies with semantic meaning — they may have intent, behavior, or
    be controlled by external or internal logic. Examples include robots, humans, or
    other autonomous actors.
    """


@dataclass(eq=False)
class Human(Agent):
    """
    Represents a human agent in the environment.

    A Person is an Agent that is not robotically actuated and does not provide kinematic
    chains, end_effectors, or robot-specific components.

    This class exists primarily for semantic distinction, so that algorithms can treat
    human agents differently from robots if needed.
    """


@dataclass(eq=False)
class Parcel(IsGraspable):
    """
    A parcel, as handled in a warehouse.
    """


@dataclass(eq=False)
class SemanticEnvironmentAnnotation(HasRootBody):
    """
    Represents a semantic annotation of the environment.
    """

    def obstacle_entities(
        self,
        *,
        search_space: BoundingBoxCollection[VolumetricBoundingBox, Point3],
        excluded_bodies: Iterable[Body] = (),
    ) -> list[Body]:
        """
        Collect the obstacle bodies to consider within ``search_space``.

        Filters out robot bodies so a robot does not treat itself as an obstacle, and
        bodies without meaningful collision geometry.

        :param search_space: The search space; its reference frame is used to look up
            the owning world.
        :param excluded_bodies: Bodies that are no obstacles either, such as an object
            to be reached into.
        :return: The obstacle bodies to consider.
        """
        world = search_space.reference_frame._world
        left_out = set(world.robot_bodies_with_collision) | set(excluded_bodies)
        return [body for body in self.bodies_with_collision if body not in left_out]

    def build_bloated_obstacle_collection(
        self,
        *,
        search_space: BoundingBoxCollection[VolumetricBoundingBox, Point3],
        semantic_wall_annotation: Wall | None = None,
        bloat_obstacles: float = 0.0,
        bloat_walls: float = 0.0,
        obstacle_height_clearance: float = 0.01,
        excluded_bodies: Iterable[Body] = (),
    ) -> BoundingBoxCollection[VolumetricBoundingBox, Point3]:
        """
        Collect and bloat this annotation's obstacle bounding boxes.

        Applies independent bloat amounts to obstacles and walls.

        :param search_space: The search space; its reference frame is used as the
            origin.
        :param semantic_wall_annotation: An optional wall annotation, bloated by its
            own rule (see :meth:`Wall.bloated_bounding_box_collection`).
        :param bloat_obstacles: Amount to expand each obstacle bounding box
            symmetrically in x and y.
        :param bloat_walls: Amount to expand wall bounding boxes in their thinner
            dimension.
        :param obstacle_height_clearance: Amount to expand every obstacle bounding box
            in z, regardless of ``bloat_obstacles``/``bloat_walls``.
        :param excluded_bodies: Bodies that are no obstacles, see
            :meth:`obstacle_entities`.
        :return: A collection of the bloated obstacle and wall bounding boxes.
        """
        world_root = search_space.reference_frame
        origin = HomogeneousTransformationMatrix(reference_frame=world_root)

        entities_to_consider = self.obstacle_entities(
            search_space=search_space, excluded_bodies=excluded_bodies
        )

        collections = (
            entity.collision.as_bounding_box_collection_at_origin(origin)
            for entity in entities_to_consider
        )
        obstacle_bounding_boxes = BoundingBoxCollection.merge_all(
            collections, world_root
        )

        bloated_obstacles = BoundingBoxCollection(
            [
                bounding_box.bloat(
                    bloat_obstacles, bloat_obstacles, obstacle_height_clearance
                )
                for bounding_box in obstacle_bounding_boxes
            ],
            world_root,
        )

        if semantic_wall_annotation is not None:
            bloated_obstacles = bloated_obstacles.merge(
                semantic_wall_annotation.bloated_bounding_box_collection(
                    origin, bloat_walls, obstacle_height_clearance
                )
            )

        return bloated_obstacles


@dataclass(eq=False)
class RoomWithWallsAndDoors(Room):
    """
    A room with a type description (e.g., Ktichen) and walls and doors.
    """

    room_type: str | None = field(kw_only=True, default=None)
    """
    Description of the type of the room in natural language.
    """

    walls: list[Wall] = field(kw_only=True, default_factory=list)
    """
    The walls enclosing this room.
    """

    doors: list[Door] = field(kw_only=True, default_factory=list)
    """
    The doors of the room.
    """


@dataclass(eq=False)
class DoorWithType(Door):
    """
    A Door that has a type description, e.g. "main entrance".
    """

    type_description: str | None = field(kw_only=True, default=None)


@dataclass(eq=False)
class Leg(HasRootBody):
    """
    A leg that supports a piece of furniture.
    """


@dataclass(eq=False)
class Cooktop(HasRootBody):
    """
    A cooktop surface for cooking.
    """


@dataclass(eq=False)
class Tool(IsGraspable, ABC):
    """
    A tool that is held by a robot's end effector to act on other bodies.
    """

    def _end_effector_name(self) -> PrefixedName:
        """
        :return: The name of the body that acts as the tool's tip, derived from the
            tool's root name.
        """
        root_name = self.root.name
        return PrefixedName(f"{root_name.name}_end_effector", root_name.prefix)

    def _find_end_effector_body(self) -> Body | None:
        if self.root._world is None:
            return None

        end_effector_name = self._end_effector_name()
        for body in self.root._world.bodies:
            if (
                body.name == end_effector_name
                or body.name.name == end_effector_name.name
            ):
                return body
        return None

    def get_tool_frame(self) -> Body:
        """
        :return: The body acting as the tool's tip, or the tool's root if no dedicated
            tip body exists.
        """
        end_effector = self._find_end_effector_body()
        if end_effector is None:
            return self.root
        return end_effector

    @abstractmethod
    def tool_alignment(self, target: Body | Pose) -> list[AlignmentPair]:
        """
        :param target: The body or pose the tool acts on.
        :return: The normal pairs that must stay aligned while the tool acts on the
            target.
        """


@dataclass(eq=False)
class ToolWithHandle(Tool, HasHandle, ABC):
    """
    A tool held by its handle, acting through a tip body located ahead of its root.

    If the tip body does not exist yet, it is created and rigidly connected to the
    tool's root.
    """

    def __post_init__(self):
        super().__post_init__()
        if self.root._world is None:
            return
        if self._find_end_effector_body() is not None:
            return
        self._create_end_effector_body()

    def _create_end_effector_body(self):
        world = self.root._world
        tip_body = Body(name=self._end_effector_name())
        with world.modify_world():
            world.add_kinematic_structure_entity(tip_body)
            world.add_connection(
                FixedConnection(
                    parent=self.root,
                    child=tip_body,
                    parent_T_connection_expression=HomogeneousTransformationMatrix.from_xyz_rpy(
                        x=0.1,
                        y=0.0,
                        z=0.0,
                        reference_frame=self.root,
                    ),
                )
            )


@dataclass(eq=False)
class Whisk(ToolWithHandle):
    """
    A whisk for mixing the contents of containers.
    """

    def tool_alignment(self, target: Body | Pose) -> list[AlignmentPair]:
        return [
            AlignmentPair(
                tip_normal=Vector3(-1, 0, 0, reference_frame=self.root),
                reference_normal=Vector3(0, 0, 1, reference_frame=target),
            )
        ]


@dataclass(eq=False)
class CuttingKnife(ToolWithHandle):
    """
    A knife for cutting food objects.
    """

    def tool_alignment(self, target: Body | Pose) -> list[AlignmentPair]:
        return [
            AlignmentPair(
                tip_normal=Vector3(1, 0, 0, reference_frame=self.root),
                reference_normal=Vector3(0, 1, 0, reference_frame=target),
            ),
            AlignmentPair(
                tip_normal=Vector3(0, 0, 1, reference_frame=self.root),
                reference_normal=Vector3(0, 0, 1, reference_frame=target),
            ),
        ]


@dataclass(eq=False)
class PouringCup(Tool, Container):
    """
    A cup for pouring liquids into containers.
    """

    def tool_alignment(self, target: Body | Pose) -> list[AlignmentPair]:
        return [
            AlignmentPair(
                tip_normal=Vector3(0, 0, 1, reference_frame=self.root),
                reference_normal=Vector3(0, 0, 1, reference_frame=target),
            )
        ]


@dataclass(eq=False)
class Sponge(Tool):
    """
    A sponge for wiping surfaces.

    .. note:: The sponge is grasped so its local Z axis points away from the gripper,
        which is why its alignments use negative Z normals unlike the other tools.
    """

    def tool_alignment(self, target: Body | Pose) -> list[AlignmentPair]:
        if isinstance(target, Body):
            return [
                AlignmentPair(
                    tip_normal=Vector3(0, 0, 1, reference_frame=self.root),
                    reference_normal=Vector3(0, 0, -1, reference_frame=target),
                )
            ]
        return [
            AlignmentPair(
                tip_normal=Vector3(0, 0, -1, reference_frame=self.root),
                reference_normal=self._pose_surface_normal(target),
            )
        ]

    def _pose_surface_normal(self, pose: Pose) -> Vector3:
        """
        :param pose: The pose whose surface normal is computed.
        :return: The pose's local Z axis expressed in the pose's reference frame.
        """
        reference_frame = (
            pose.reference_frame if pose.reference_frame is not None else self.root
        )
        rotation = pose.rotation_matrix.to_np()[:3, :3]
        return Vector3.from_iterable(
            rotation @ np.array([0.0, 0.0, 1.0]),
            reference_frame=reference_frame,
        )


@dataclass(eq=False)
class Microwave(IsStorageSpace, HasDoors):
    """
    A microwave oven, a kitchen appliance with a door that heats food placed inside it
    using microwave radiation.
    """


@dataclass(eq=False)
class Hood(HasRootBody):
    """
    A range hood mounted above a cooktop that vents cooking fumes.
    """


@dataclass(eq=False)
class Toaster(HasRootBody):
    """
    A countertop appliance for toasting slices of bread.
    """


@dataclass(eq=False)
class CoffeeMachine(HasRootBody):
    """
    A countertop appliance that brews coffee.
    """

    _synonyms = {"coffe"}


# %% garments


class TShirtLandmark(StrEnum):
    """
    The points that outline a T-shirt lying spread out, as in the T-shirt model of Miller
    et al., *A Geometric Approach to Robotic Laundry Folding* (IJRR 2012). Left and right
    are the wearer's. The members follow the outline from the right hem corner over the
    collar to the left hem corner.
    """

    RIGHT_HEM = "right_hem"
    """
    Where the hem meets the right side seam.
    """

    RIGHT_ARMPIT = "right_armpit"
    """
    Where the right side seam meets the seam under the right sleeve.
    """

    RIGHT_SLEEVE_BOTTOM = "right_sleeve_bottom"
    """
    Where the right cuff meets the seam under the right sleeve.
    """

    RIGHT_SLEEVE_TOP = "right_sleeve_top"
    """
    Where the right cuff meets the seam over the right sleeve.
    """

    RIGHT_SHOULDER = "right_shoulder"
    """
    The point of the right shoulder seam above the right armpit, where the sleeve
    begins.
    """

    RIGHT_COLLAR = "right_collar"
    """
    Where the neckline meets the right shoulder seam.
    """

    LEFT_COLLAR = "left_collar"
    """
    Where the neckline meets the left shoulder seam.
    """

    LEFT_SHOULDER = "left_shoulder"
    """
    The point of the left shoulder seam above the left armpit, where the sleeve begins.
    """

    LEFT_SLEEVE_TOP = "left_sleeve_top"
    """
    Where the left cuff meets the seam over the left sleeve.
    """

    LEFT_SLEEVE_BOTTOM = "left_sleeve_bottom"
    """
    Where the left cuff meets the seam under the left sleeve.
    """

    LEFT_ARMPIT = "left_armpit"
    """
    Where the left side seam meets the seam under the left sleeve.
    """

    LEFT_HEM = "left_hem"
    """
    Where the hem meets the left side seam.
    """

    @classmethod
    def from_keypoint(cls, *, keypoint: TShirtKeypoint) -> TShirtLandmark:
        """
        :param keypoint: A keypoint the T-shirt keypoint model finds.
        :return: The landmark at the keypoint.

        .. note::
           The model cannot tell the front of a T-shirt from its back, so it names the
           sides by where they lie in the image instead of by the wearer.
        """
        match keypoint:
            case TShirtKeypoint.SHOULDER_LEFT:
                return cls.LEFT_SHOULDER
            case TShirtKeypoint.NECK_LEFT:
                return cls.LEFT_COLLAR
            case TShirtKeypoint.NECK_RIGHT:
                return cls.RIGHT_COLLAR
            case TShirtKeypoint.SHOULDER_RIGHT:
                return cls.RIGHT_SHOULDER
            case TShirtKeypoint.SLEEVE_RIGHT_TOP:
                return cls.RIGHT_SLEEVE_TOP
            case TShirtKeypoint.SLEEVE_RIGHT_BOTTOM:
                return cls.RIGHT_SLEEVE_BOTTOM
            case TShirtKeypoint.ARMPIT_RIGHT:
                return cls.RIGHT_ARMPIT
            case TShirtKeypoint.WAIST_RIGHT:
                return cls.RIGHT_HEM
            case TShirtKeypoint.WAIST_LEFT:
                return cls.LEFT_HEM
            case TShirtKeypoint.ARMPIT_LEFT:
                return cls.LEFT_ARMPIT
            case TShirtKeypoint.SLEEVE_LEFT_BOTTOM:
                return cls.LEFT_SLEEVE_BOTTOM
            case TShirtKeypoint.SLEEVE_LEFT_TOP:
                return cls.LEFT_SLEEVE_TOP


class LandmarkKnowledge(StrEnum):
    """
    How the position of a landmark of a garment is known.
    """

    OBSERVED = "observed"
    """
    The latest observation of the garment saw the landmark there.
    """

    PREDICTED = "predicted"
    """
    The landmark was last seen elsewhere, and is expected there from what happened to
    the garment since, such as being carried by a gripper.
    """


@dataclass(kw_only=True)
class TShirtLandmarkPosition:
    """
    Where a landmark of a T-shirt lies.
    """

    landmark: TShirtLandmark
    """
    The landmark.
    """

    position: Point3
    """
    Where the landmark lies, in a frame it moves with: the gripper holding it, or the
    world when nothing does.
    """

    knowledge: LandmarkKnowledge = LandmarkKnowledge.OBSERVED
    """
    How the position is known.
    """


# %% garment folding


@dataclass(kw_only=True, frozen=True)
class GarmentPoint:
    """
    A point of a T-shirt midway between landmarks, or a landmark itself when it is
    given by one.
    """

    landmarks: tuple[TShirtLandmark, ...]
    """
    The landmarks the point lies midway between.
    """

    @classmethod
    def from_landmark(cls, *, landmark: TShirtLandmark) -> Self:
        """
        :param landmark: A landmark.
        :return: The point at the landmark.
        """
        return cls(landmarks=(landmark,))

    @classproperty
    def neck_middle(cls) -> GarmentPoint:
        """
        The middle of the neck hole, between the collar points.
        """
        return cls(landmarks=(TShirtLandmark.LEFT_COLLAR, TShirtLandmark.RIGHT_COLLAR))

    @classproperty
    def hem_middle(cls) -> GarmentPoint:
        """
        The middle of the hem, between the hem corners.
        """
        return cls(landmarks=(TShirtLandmark.LEFT_HEM, TShirtLandmark.RIGHT_HEM))


@dataclass(kw_only=True, frozen=True)
class Placement(ABC):
    """
    Where a fold move lays the point it grasped, worked out from where the landmarks of
    the T-shirt lie when the move begins.
    """

    @abstractmethod
    def target(self, *, t_shirt: TShirt, grasped: Point3) -> Point3:
        """
        :param t_shirt: The T-shirt being folded.
        :param grasped: Where the grasped point lies, in the world's root frame.
        :return: Where the move lays the grasped point, in the world's root frame.
        :raises LandmarkPositionUnknown: If the position of a landmark the placement
            depends on is not known.
        """


@dataclass(kw_only=True, frozen=True)
class OntoPoint(Placement):
    """
    Lays the grasped point onto another point of the T-shirt.
    """

    point: GarmentPoint
    """
    The point the grasped point is laid onto.
    """

    def target(self, *, t_shirt: TShirt, grasped: Point3) -> Point3:
        return t_shirt.point_position(point=self.point)


@dataclass(kw_only=True, frozen=True)
class OntoMidline(Placement):
    """
    Lays the grasped point onto the line midway between two points of the T-shirt, as
    the centre line lies midway between the hem corners, where it is nearest.
    """

    first: GarmentPoint
    """
    One of the points the line lies midway between.
    """

    second: GarmentPoint
    """
    The other point the line lies midway between.
    """

    def target(self, *, t_shirt: TShirt, grasped: Point3) -> Point3:
        first = t_shirt.point_position(point=self.first).to_np()[:3]
        second = t_shirt.point_position(point=self.second).to_np()[:3]
        across = (second - first) / np.linalg.norm(second - first)
        point = grasped.to_np()[:3]
        laid = point - np.dot(point - (first + second) / 2.0, across) * across
        return Point3.from_iterable(laid, reference_frame=grasped.reference_frame)


@dataclass(kw_only=True, frozen=True)
class AcrossLine(Placement):
    """
    Lays the grasped point where folding the T-shirt over the line through two of its
    points takes it: half a turn about the line.
    """

    start: GarmentPoint
    """
    One point of the fold line.
    """

    end: GarmentPoint
    """
    The other point of the fold line.
    """

    def target(self, *, t_shirt: TShirt, grasped: Point3) -> Point3:
        start = t_shirt.point_position(point=self.start)
        end = t_shirt.point_position(point=self.end)
        nearest, _ = grasped.project_to_line(start, end - start)
        return nearest + (nearest - grasped)


@dataclass(kw_only=True, frozen=True)
class FoldMove:
    """
    One gripper's part of a fold stage: grasping a point of the T-shirt and laying it
    down elsewhere.
    """

    grasped: GarmentPoint
    """
    The point the gripper grasps.
    """

    placement: Placement
    """
    Where the gripper lays the grasped point.
    """

    def target(self, *, t_shirt: TShirt) -> Point3:
        """
        :param t_shirt: The T-shirt being folded, its landmarks where they lie before
            the move.
        :return: Where the move lays the grasped point, in the world's root frame.
        :raises LandmarkPositionUnknown: If the position of a landmark the move depends
            on is not known.
        """
        return self.placement.target(
            t_shirt=t_shirt, grasped=t_shirt.point_position(point=self.grasped)
        )


@dataclass(kw_only=True, frozen=True)
class FoldStage:
    """
    The moves made at once, one per gripper, as in the stages of a FoldNet folding
    demonstration (Chen et al., *FoldNet*, RA-L 2026).
    """

    moves: tuple[FoldMove, ...]
    """
    The moves, each worked out from where the landmarks lie when the stage begins.
    """


class FoldingStyle(StrEnum):
    """
    A way to fold a T-shirt that lies spread out, front or back up, as a sequence of
    stages. Left and right are the wearer's.
    """

    TWO_FOLD = "two_fold"
    """
    The top is laid down so the neck middle lies on the hem middle; then on each side
    the collar point is laid onto the neck middle and the shoulder onto the centre line.
    """

    SLEEVES_IN_BOTTOM_UP = "sleeves_in_bottom_up"
    """
    Each sleeve is folded onto the body over the line from its shoulder to the hem
    corner below, then the bottom half is folded up onto the top, as FoldNet's
    *T-Shirt-1*.
    """

    SLEEVES_IN_SIDE_OVER = "sleeves_in_side_over"
    """
    The sleeves are folded in as in :attr:`SLEEVES_IN_BOTTOM_UP`, then the left half is
    folded over the centre line onto the right half, as FoldNet's *T-Shirt-2*.
    """

    @property
    def stages(self) -> tuple[FoldStage, ...]:
        """
        The stages of the folding, in the order they are made.
        """
        match self:
            case FoldingStyle.TWO_FOLD:
                return (
                    FoldStage(
                        moves=(
                            FoldMove(
                                grasped=GarmentPoint.neck_middle,
                                placement=OntoPoint(point=GarmentPoint.hem_middle),
                            ),
                        )
                    ),
                    self.collar_and_shoulder_in(
                        collar=TShirtLandmark.LEFT_COLLAR,
                        shoulder=TShirtLandmark.LEFT_SHOULDER,
                    ),
                    self.collar_and_shoulder_in(
                        collar=TShirtLandmark.RIGHT_COLLAR,
                        shoulder=TShirtLandmark.RIGHT_SHOULDER,
                    ),
                )
            case FoldingStyle.SLEEVES_IN_BOTTOM_UP:
                bottom_up = AcrossLine(
                    start=GarmentPoint(
                        landmarks=(
                            TShirtLandmark.RIGHT_HEM,
                            TShirtLandmark.RIGHT_SHOULDER,
                        )
                    ),
                    end=GarmentPoint(
                        landmarks=(
                            TShirtLandmark.LEFT_HEM,
                            TShirtLandmark.LEFT_SHOULDER,
                        )
                    ),
                )
                return (
                    *self.sleeves_in,
                    self.stage_moving(
                        landmarks=(TShirtLandmark.RIGHT_HEM, TShirtLandmark.LEFT_HEM),
                        placement=bottom_up,
                    ),
                )
            case FoldingStyle.SLEEVES_IN_SIDE_OVER:
                centre_line = AcrossLine(
                    start=GarmentPoint.neck_middle, end=GarmentPoint.hem_middle
                )
                return (
                    *self.sleeves_in,
                    self.stage_moving(
                        landmarks=(
                            TShirtLandmark.LEFT_SHOULDER,
                            TShirtLandmark.LEFT_HEM,
                        ),
                        placement=centre_line,
                    ),
                )

    @classproperty
    def sleeves_in(cls) -> tuple[FoldStage, FoldStage]:
        """
        The stages folding each sleeve onto the body over the line from its shoulder to
        the hem corner below, right sleeve first.
        """
        return tuple(
            cls.stage_moving(
                landmarks=(sleeve_top, sleeve_bottom),
                placement=AcrossLine(
                    start=GarmentPoint.from_landmark(landmark=shoulder),
                    end=GarmentPoint.from_landmark(landmark=hem),
                ),
            )
            for sleeve_top, sleeve_bottom, shoulder, hem in (
                (
                    TShirtLandmark.RIGHT_SLEEVE_TOP,
                    TShirtLandmark.RIGHT_SLEEVE_BOTTOM,
                    TShirtLandmark.RIGHT_SHOULDER,
                    TShirtLandmark.RIGHT_HEM,
                ),
                (
                    TShirtLandmark.LEFT_SLEEVE_TOP,
                    TShirtLandmark.LEFT_SLEEVE_BOTTOM,
                    TShirtLandmark.LEFT_SHOULDER,
                    TShirtLandmark.LEFT_HEM,
                ),
            )
        )

    @staticmethod
    def stage_moving(
        *, landmarks: tuple[TShirtLandmark, ...], placement: Placement
    ) -> FoldStage:
        """
        :param landmarks: The landmarks to grasp, one per gripper.
        :param placement: Where each of them is laid.
        :return: The stage laying each landmark as the placement says.
        """
        return FoldStage(
            moves=tuple(
                FoldMove(
                    grasped=GarmentPoint.from_landmark(landmark=landmark),
                    placement=placement,
                )
                for landmark in landmarks
            )
        )

    @staticmethod
    def collar_and_shoulder_in(
        *, collar: TShirtLandmark, shoulder: TShirtLandmark
    ) -> FoldStage:
        """
        :param collar: The collar point of the side to fold in.
        :param shoulder: The shoulder of the side to fold in.
        :return: The stage laying the collar point onto the neck middle and the shoulder
            onto the centre line, midway between the hem corners.
        """
        return FoldStage(
            moves=(
                FoldMove(
                    grasped=GarmentPoint.from_landmark(landmark=collar),
                    placement=OntoPoint(point=GarmentPoint.neck_middle),
                ),
                FoldMove(
                    grasped=GarmentPoint.from_landmark(landmark=shoulder),
                    placement=OntoMidline(
                        first=GarmentPoint.from_landmark(
                            landmark=TShirtLandmark.LEFT_HEM
                        ),
                        second=GarmentPoint.from_landmark(
                            landmark=TShirtLandmark.RIGHT_HEM
                        ),
                    ),
                ),
            )
        )


@dataclass(eq=False, kw_only=True)
class TShirt(Cloth, IsPerceivable):
    """
    A T-shirt, whose shape is known by where its landmarks lie, and which is taken hold
    of at a landmark in any orientation a plan chooses.

    Its root body locates the T-shirt and does not follow the cloth; the landmarks do.
    Each of the methods changing the landmarks runs within a modification of the world.
    """

    fabric: Fabric = field(default_factory=Cotton, hash=False)
    """
    The kind of cloth the T-shirt is made of.
    """

    landmark_positions: list[TShirtLandmarkPosition] = field(
        default_factory=list, hash=False
    )
    """
    Where the landmarks lie whose position is known; a landmark nobody knows the
    position of is missing.
    """

    folding_style: FoldingStyle | None = field(default=None, hash=False)
    """
    How the T-shirt is to be folded, or ``None`` if no way was chosen.
    """

    def landmark_position(self, *, landmark: TShirtLandmark) -> TShirtLandmarkPosition:
        """
        :param landmark: The landmark to look up.
        :return: Where the landmark lies.
        :raises LandmarkPositionUnknown: If the position of the landmark is not known.
        """
        for landmark_position in self.landmark_positions:
            if landmark_position.landmark is landmark:
                return landmark_position
        raise LandmarkPositionUnknown(t_shirt=self, landmark=landmark)

    def point_position(self, *, point: GarmentPoint) -> Point3:
        """
        :param point: A point of the T-shirt.
        :return: Where the point lies now, in the world's root frame.
        :raises LandmarkPositionUnknown: If the position of one of the landmarks the
            point lies between is not known.
        """
        positions = [
            self._world.transform(
                self.landmark_position(landmark=landmark).position, self._world.root
            ).to_np()[:3]
            for landmark in point.landmarks
        ]
        return Point3.from_iterable(
            np.mean(positions, axis=0), reference_frame=self._world.root
        )

    @synchronized_attribute_modification
    def merge_observation(self, *, observation: list[TShirtLandmarkPosition]) -> None:
        """
        Take the landmarks an observation saw where it saw them, and keep the others
        where they were known to lie, as predicted, since they may have been hidden.

        :param observation: Where the observation saw the landmarks it saw.
        """
        observed = {landmark_position.landmark for landmark_position in observation}
        kept = [
            TShirtLandmarkPosition(
                landmark=landmark_position.landmark,
                position=landmark_position.position,
                knowledge=LandmarkKnowledge.PREDICTED,
            )
            for landmark_position in self.landmark_positions
            if landmark_position.landmark not in observed
        ]
        self.landmark_positions = sorted(
            [*kept, *observation],
            key=lambda landmark_position: list(TShirtLandmark).index(
                landmark_position.landmark
            ),
        )

    def landmark_grasp(
        self, *, landmark: TShirtLandmark, orientation: RotationMatrix
    ) -> GraspCandidate:
        """
        :param landmark: The landmark to take the T-shirt by.
        :param orientation: How the grasp frame is turned: approached along its x-axis
            and closed along its y-axis.
        :return: The :meth:`pinch_at` where the landmark lies now, turned as
            `orientation`.
        :raises LandmarkPositionUnknown: If the position of the landmark is not known.
        """
        world = self._world
        world_T_surface = HomogeneousTransformationMatrix.from_point_rotation_matrix(
            point=world.transform(
                self.landmark_position(landmark=landmark).position, world.root
            ),
            rotation_matrix=world.transform(orientation, world.root),
            reference_frame=world.root,
        )
        return self.pinch_at(surface_pose=world_T_surface.pose)

    @synchronized_attribute_modification
    def hold_landmarks_near(
        self, *, grasp_point: Point3, radius: float
    ) -> list[TShirtLandmark]:
        """
        Make the landmarks within ``radius`` of a grasp point move with the frame the
        grasp point is given in, such as a gripper's, as predicted.

        :param grasp_point: Where the cloth is held, in the frame that holds it.
        :param radius: How far from the grasp point a landmark may lie to be held, in
            metres.
        :return: The landmarks held.
        """
        holding_frame = grasp_point.reference_frame
        held = []
        for index, landmark_position in enumerate(self.landmark_positions):
            position = self._world.transform(landmark_position.position, holding_frame)
            if (position - grasp_point).norm() > radius:
                continue
            self.landmark_positions[index] = TShirtLandmarkPosition(
                landmark=landmark_position.landmark,
                position=position,
                knowledge=LandmarkKnowledge.PREDICTED,
            )
            held.append(landmark_position.landmark)
        return held

    @synchronized_attribute_modification
    def release_landmarks_held_by(
        self, *, holding_frame: KinematicStructureEntity
    ) -> None:
        """
        Leave the landmarks a frame held where the frame let go of them, as predicted.

        :param holding_frame: The frame that held them.
        """
        self.landmark_positions = [
            TShirtLandmarkPosition(
                landmark=landmark_position.landmark,
                position=self._world.transform(
                    landmark_position.position, self._world.root
                ),
                knowledge=LandmarkKnowledge.PREDICTED,
            )
            if landmark_position.position.reference_frame is holding_frame
            else landmark_position
            for landmark_position in self.landmark_positions
        ]

    @synchronized_attribute_modification
    def forget_landmarks(self, *, landmarks: list[TShirtLandmark]) -> None:
        """
        Forget where landmarks lie, once nothing predicts where they went, such as when
        the cloth hangs from a gripper.

        :param landmarks: The landmarks to forget.
        """
        self.landmark_positions = [
            landmark_position
            for landmark_position in self.landmark_positions
            if landmark_position.landmark not in landmarks
        ]

    @synchronized_attribute_modification
    def add_cloth_sheet(
        self, *, surface: Mesh, mass: float, color: Color | None = None
    ) -> None:
        """
        Make a physical simulation deform this T-shirt, as a sheet of its fabric named
        after it.

        :param surface: The triangles of the sheet, placed in the world frame.
        :param mass: The mass of the whole T-shirt, in kilograms.
        :param color: The color the T-shirt is drawn in, the sheet's default if omitted.
        """
        self.add_simulator_property(
            ClothSheet(
                name=self.name.name,
                surface=surface,
                mass=mass,
                fabric=self.fabric,
                color=color if color is not None else Color(),
            )
        )


# %% laundry


@dataclass(eq=False, kw_only=True)
class LaundryBasket(Container, HasCaseAsRootBody, IsPerceivable):
    """
    A basket that laundry is kept and carried in, open at the top.
    """

    @classproperty
    def _hole_direction_axis(cls) -> Vector3:
        return Vector3.Z()

    @property
    def laundry(self) -> Cloth | None:
        """
        The cloth standing for the laundry in the basket, whose root hangs off the
        basket's root, or ``None`` if the basket holds none.
        """
        return next(
            (
                cloth
                for cloth in self._world.get_semantic_annotations_by_type(Cloth)
                if cloth.root.parent_kinematic_structure_entity is self.root
            ),
            None,
        )
