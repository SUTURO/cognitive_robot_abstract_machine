"""
Reads CRAM worlds into world graphs, the maps a planner plans on.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import dataclass, field, replace
from functools import cached_property

import numpy as np
from krrood.entity_query_language.utils import camel_case_to_words
from semantic_digital_twin.robots.robot_parts import AbstractRobot, EndEffector
from semantic_digital_twin.semantic_annotations import semantic_annotations
from semantic_digital_twin.semantic_annotations.mixins import (
    HasRootBody,
    HasSeatPlaces,
    HasSupportingSurface,
    IsGraspable,
)
from semantic_digital_twin.semantic_annotations.part_whole.furniture_parts import (
    HasCounterTop,
    HasDoors,
)
from semantic_digital_twin.semantic_annotations.part_whole.relationship import HasParts
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Door,
    Drawer,
    Floor,
    Furniture,
    Handle,
    Room,
    RoomWithWallsAndDoors,
    Sink,
    TrashCan,
)
from semantic_digital_twin.spatial_computations.raytracer import RayTracer
from typing_extensions import TYPE_CHECKING, Self

from cramspeech.inference.exceptions import NotExactlyOneRobot
from cramspeech.planning_core.world import (
    HouseholdItemNode,
    ObjectNode,
    PlaceCapability,
    PlaceNode,
    RoomNode,
    WorldGraph,
    WorldSnapshot,
)

if TYPE_CHECKING:
    from semantic_digital_twin.world import World
    from semantic_digital_twin.world_description.geometry import VolumetricBoundingBox
    from semantic_digital_twin.world_description.world_entity import (
        Body,
        KinematicStructureEntity,
        SemanticAnnotation,
    )


# %% types of household items
@dataclass(frozen=True, kw_only=True)
class HouseholdItemType:
    """
    What all pieces of furniture or all objects of one type have in common.
    """

    label: str
    """
    The words for the type.
    """

    category_labels: tuple[str, ...] = ()
    """
    The words for the more general types, the closest first.
    """

    capabilities: frozenset[PlaceCapability] = frozenset()
    """
    What the furniture can be used for.
    """

    @classmethod
    def from_annotation_class(
        cls, *, annotation_class: type[SemanticAnnotation]
    ) -> Self:
        """
        :param annotation_class: A class of furniture or objects.
        :return: The type the class describes.
        """
        return cls(
            label=camel_case_to_words(annotation_class.__name__),
            category_labels=tuple(
                camel_case_to_words(base.__name__)
                for base in annotation_class.__mro__[1:]
                if base.__module__ == semantic_annotations.__name__
            ),
            capabilities=cls.read_capabilities(annotation_class=annotation_class),
        )

    @staticmethod
    def read_capabilities(
        *, annotation_class: type[SemanticAnnotation]
    ) -> frozenset[PlaceCapability]:
        """
        :param annotation_class: A class of furniture or objects.
        :return: What items of the class can be used for as a place.
        """
        if issubclass(annotation_class, TrashCan):
            return frozenset({PlaceCapability.TRASH_RECEPTACLE})
        classes_by_capability: dict[PlaceCapability, tuple[type, ...]] = {
            PlaceCapability.SUPPORTING_SURFACE: (HasSupportingSurface, HasCounterTop),
            PlaceCapability.SEAT: (HasSeatPlaces,),
        }
        return frozenset(
            capability
            for capability, classes in classes_by_capability.items()
            if issubclass(annotation_class, classes)
        )


# %% building a world graph
@dataclass(kw_only=True)
class WorldGraphBuilder:
    """
    Collects the rooms, places and objects of one world and gives each an identifier.
    """

    rooms: list[RoomNode] = field(default_factory=list)
    """
    The rooms added so far.
    """

    places: list[PlaceNode] = field(default_factory=list)
    """
    The floors and the furniture added so far.
    """

    objects: list[ObjectNode] = field(default_factory=list)
    """
    The objects added so far.
    """

    held_objects: list[HouseholdItemNode] = field(default_factory=list)
    """
    The objects in the hands of the robot added so far.
    """

    label_counts: Counter[str] = field(default_factory=Counter)
    """
    How many identifiers each label has been given.
    """

    def create_identifier(self, *, label: str) -> str:
        """
        :param label: The words for a room, a place or an object.
        :return: The label in snake case with the next free number, such as
            ``side_table_2``.
        """
        self.label_counts[label] += 1
        return f"{label.replace(' ', '_')}_{self.label_counts[label]}"

    def add_room(self, *, kind: str) -> PlaceNode:
        """
        Add a room together with its floor.

        :param kind: The words for the type of the room.
        :return: The floor of the room.
        """
        room = RoomNode(identifier=self.create_identifier(label=kind), kind=kind)
        self.rooms.append(room)
        return self.add_place(
            item_type=HouseholdItemType(
                label=PlaceCapability.FLOOR.value,
                capabilities=frozenset({PlaceCapability.FLOOR}),
            ),
            room_identifier=room.identifier,
        )

    def add_place(
        self, *, item_type: HouseholdItemType, room_identifier: str
    ) -> PlaceNode:
        """
        :param item_type: The type of the place.
        :param room_identifier: The room the place is in.
        :return: The added place.
        """
        place = PlaceNode(
            identifier=self.create_identifier(label=item_type.label),
            label=item_type.label,
            category_labels=item_type.category_labels,
            room_identifier=room_identifier,
            capabilities=item_type.capabilities,
        )
        self.places.append(place)
        return place

    def add_object(
        self, *, item_type: HouseholdItemType, place: PlaceNode, is_enclosed: bool
    ) -> None:
        """
        :param item_type: The type of the object.
        :param place: The place the object is at.
        :param is_enclosed: Whether the place hides the object while it is closed.
        """
        self.objects.append(
            ObjectNode(
                identifier=self.create_identifier(label=item_type.label),
                label=item_type.label,
                category_labels=item_type.category_labels,
                place_identifier=place.identifier,
                is_enclosed=is_enclosed,
            )
        )

    def add_held_object(self, *, item_type: HouseholdItemType) -> None:
        """
        :param item_type: The type of an object in the hands of the robot.
        """
        self.held_objects.append(
            HouseholdItemNode(
                identifier=self.create_identifier(label=item_type.label),
                label=item_type.label,
                category_labels=item_type.category_labels,
            )
        )

    def build(self) -> WorldGraph:
        """
        :return: The graph of everything added so far.
        """
        return WorldGraph(
            rooms=tuple(self.rooms),
            places=tuple(self.places),
            objects=tuple(self.objects),
            held_objects=tuple(self.held_objects),
        )


# %% CRAM worlds
@dataclass(frozen=True, kw_only=True)
class ReadWorld:
    """
    What was read from a CRAM world, with the places its rooms and furniture became.
    """

    world_graph: WorldGraph
    """
    The rooms, places and objects of the world.
    """

    floors: dict[Room | None, PlaceNode]
    """
    The floor of each room, or of no room if the world has none.
    """

    furniture_places: dict[HasRootBody, PlaceNode]
    """
    The place of each piece of furniture.
    """


@dataclass(kw_only=True)
class WorldGraphReader:
    """
    Reads the rooms, the furniture and the objects of a CRAM world that have a semantic
    annotation.

    .. warning:: Create a new reader after furniture or objects were added, removed or
        moved, or the robot took or let go of something. These are read only once.
    """

    world: World
    """
    The world to read.
    """

    minimum_opening_ratio: float = 0.9
    """
    How far a door or drawer has to stand open for its furniture to count as open, from
    0 for closed to 1 for fully open.
    """

    undivided_world_kind: str = "apartment"
    """
    The words for the one room a world without rooms becomes.
    """

    @cached_property
    def parts(self) -> frozenset[SemanticAnnotation]:
        """
        The doors, drawers and other parts of furniture and objects.

        A sink is not one of them, but furniture of its own.
        """
        return frozenset(
            part
            for whole in self.world.semantic_annotations
            if isinstance(whole, HasParts)
            for part in whole.parts
            if not isinstance(part, Sink)
        )

    @cached_property
    def furniture(self) -> dict[KinematicStructureEntity, HasRootBody]:
        """
        The furniture that is a place of its own, by its root.

        Furniture without a root, such as a
        :class:`~semantic_digital_twin.semantic_annotations.semantic_annotations.Bed`, is
        left out.
        """
        return {
            annotation.root: annotation
            for annotation in self.world.semantic_annotations
            if isinstance(annotation, (Furniture, HasDoors, Sink))
            and isinstance(annotation, HasRootBody)
            and annotation not in self.parts
        }

    @cached_property
    def furniture_closures(self) -> dict[HasRootBody, list[Door | Drawer]]:
        """
        The doors and drawers of each piece of furniture that has any.
        """
        closures: defaultdict[HasRootBody, list[Door | Drawer]] = defaultdict(list)
        for annotation in self.world.semantic_annotations:
            if not isinstance(annotation, (Door, Drawer)):
                continue
            furniture = self.find_parent_furniture(entity=annotation.root)
            if furniture is not None:
                closures[furniture].append(annotation)
        return dict(closures)

    @cached_property
    def objects(self) -> list[IsGraspable]:
        """
        The objects the robot can pick up.
        """
        return [
            annotation
            for annotation in self.world.get_semantic_annotations_by_type(
                semantic_annotation_type=IsGraspable
            )
            if not isinstance(annotation, (Door, Furniture, Handle))
            and annotation not in self.parts
        ]

    @cached_property
    def object_boxes(self) -> dict[IsGraspable, VolumetricBoundingBox]:
        """
        The bounding box of each object with geometry, in the frame of the world root.
        """
        return {
            item: item.bounding_box_collection_in_frame(
                reference_frame=self.world.root
            ).bounding_box()
            for item in self.objects
            if item.bodies_with_collision
        }

    @cached_property
    def held_bodies(self) -> frozenset[Body]:
        """
        The bodies in the grippers and other end effectors of all robots.
        """
        return frozenset(
            body
            for end_effector in self.world.get_semantic_annotations_by_type(
                semantic_annotation_type=EndEffector
            )
            for body in end_effector.held_bodies
        )

    @cached_property
    def furniture_by_body(self) -> dict[Body, HasRootBody]:
        """
        The furniture each body with geometry belongs to, without the bodies of objects.
        """
        object_bodies = {body for item in self.objects for body in item.bodies}
        furniture_by_body = {
            body: self.find_parent_furniture(entity=body)
            for body in self.world.bodies_with_collision
            if body not in object_bodies
        }
        return {
            body: furniture
            for body, furniture in furniture_by_body.items()
            if furniture is not None
        }

    @cached_property
    def furniture_boxes(self) -> dict[Body, VolumetricBoundingBox]:
        """
        The bounding box of each body of furniture, in the frame of the body.
        """
        return {
            body: body.collision.bounding_box_collection_in_frame(
                reference_frame=body
            ).bounding_box()
            for body in self.furniture_by_body
        }

    @cached_property
    def supporting_bodies(self) -> frozenset[Body]:
        """
        The bodies that say where an object resting on them is: those of furniture, of
        the floors and those the robot holds.
        """
        floors = self.world.get_semantic_annotations_by_type(
            semantic_annotation_type=Floor
        )
        return self.held_bodies.union(
            self.furniture_by_body, (floor.root for floor in floors)
        )

    @cached_property
    def supports(self) -> dict[IsGraspable, Body]:
        """
        The body of furniture, floor or held object that comes first straight below the
        center of each object.
        """
        # A new ray tracer: the world's own one is shared, so nothing may be removed
        # from it, and it misses some bodies added later.
        ray_tracer = RayTracer(world=self.world)
        ray_tracer.scene.delete_geometry(
            [
                ray_tracer.scene.graph[node][1]
                for node, body_index in ray_tracer.scene_to_index.items()
                if ray_tracer.index_to_body[body_index] not in self.supporting_bodies
            ]
        )
        items = list(self.object_boxes)
        if not items or not ray_tracer.scene.geometry:
            return {}
        root_P_items = np.array([self.object_boxes[item].center[:3] for item in items])
        hits = ray_tracer.ray_test(
            origin_points=root_P_items,
            target_points=root_P_items - np.array([0.0, 0.0, 1.0]),
        )
        return {
            items[ray_index]: body
            for ray_index, body in zip(hits.ray_indices, hits.bodies)
        }

    def read_snapshot(self) -> WorldSnapshot:
        """
        :return: The graph of the world, with the room the robot is
            in and the furniture that stands open.
        :raises NotExactlyOneRobot: If the world has no robot or several.
        """
        robots = self.world.get_semantic_annotations_by_type(
            semantic_annotation_type=AbstractRobot
        )
        if len(robots) != 1:
            raise NotExactlyOneRobot(robot_count=len(robots))
        read_world = self.read_world()
        return WorldSnapshot(
            world_graph=read_world.world_graph,
            robot_location=read_world.floors[
                self.find_room(item=robots[0])
            ].room_identifier,
            open_containers=frozenset(
                read_world.furniture_places[furniture].identifier
                for furniture, closures in self.furniture_closures.items()
                if any(self.stands_open(closure=closure) for closure in closures)
            ),
        )

    def stands_open(self, *, closure: Door | Drawer) -> bool:
        """
        :param closure: A door or drawer.
        :return: Whether it stands open by at least :attr:`minimum_opening_ratio`. One
            that cannot move or lacks a limit never does.
        """
        joint = closure.movable_joint
        if joint is None:
            return False
        limits = joint.dof.limits
        limit_positions = {limits.lower.position, limits.upper.position}
        if None in limit_positions or len(limit_positions) == 1:
            return False
        opening_ratio = closure.opening_ratio
        if abs(limits.upper.position) < abs(limits.lower.position):
            # It opens towards its lower limit, from which the ratio counts.
            opening_ratio = 1 - opening_ratio
        return opening_ratio >= self.minimum_opening_ratio

    def read_world(self) -> ReadWorld:
        """
        :return: The rooms, places and objects of the world.
        """
        builder = WorldGraphBuilder()
        floors: dict[Room | None, PlaceNode] = {
            room: builder.add_room(kind=self.read_room_kind(room=room))
            for room in self.world.get_semantic_annotations_by_type(
                semantic_annotation_type=Room
            )
        }
        if not floors:
            floors[None] = builder.add_room(kind=self.undivided_world_kind)
        places: dict[HasRootBody, PlaceNode] = {
            furniture: builder.add_place(
                item_type=self.read_furniture_type(furniture=furniture),
                room_identifier=floors[self.find_room(item=furniture)].room_identifier,
            )
            for furniture in self.furniture.values()
        }
        for item in self.objects:
            item_type = HouseholdItemType.from_annotation_class(
                annotation_class=type(item)
            )
            if self.is_held(item=item):
                builder.add_held_object(item_type=item_type)
                continue
            furniture = self.find_furniture(item=item)
            place = places.get(furniture) or floors[self.find_room(item=item)]
            builder.add_object(
                item_type=item_type,
                place=place,
                is_enclosed=PlaceCapability.OPENABLE in place.capabilities
                and self.is_inside(item=item, furniture=furniture),
            )
        return ReadWorld(
            world_graph=builder.build(), floors=floors, furniture_places=places
        )

    def read_furniture_type(self, *, furniture: HasRootBody) -> HouseholdItemType:
        """
        :param furniture: A piece of furniture.
        :return: The type of its class, which opens if this piece is or has a door or a
            drawer.
        """
        item_type = HouseholdItemType.from_annotation_class(
            annotation_class=type(furniture)
        )
        if furniture not in self.furniture_closures:
            return item_type
        return replace(
            item_type,
            capabilities=item_type.capabilities | {PlaceCapability.OPENABLE},
        )

    @staticmethod
    def read_room_kind(*, room: Room) -> str:
        """
        :param room: A room of the world.
        :return: The words for its stated room type, else those for its class.
        """
        if isinstance(room, RoomWithWallsAndDoors) and room.room_type:
            return room.room_type.replace("_", " ").lower()
        return camel_case_to_words(type(room).__name__)

    def find_room(self, *, item: HasRootBody) -> Room | None:
        """
        :param item: A piece of furniture, an object or a robot.
        :return: The room whose floor is closest to the item, or nothing if the world has
            no rooms.
        """
        return min(
            self.world.get_semantic_annotations_by_type(semantic_annotation_type=Room),
            key=lambda room: self.compute_floor_distance(item=item, room=room),
            default=None,
        )

    def compute_floor_distance(self, *, item: HasRootBody, room: Room) -> float:
        """
        :param item: A piece of furniture, an object or a robot.
        :param room: A room of the world.
        :return: The distance from the origin of the item to the bounding box of the
            floor, in meters.
        """
        floor_boxes = room.floor.bounding_box_collection_in_frame(
            reference_frame=room.floor.root
        )
        bounds = floor_boxes.bounding_box().to_array_bounds()
        floor_P_item = self.world.transform(
            spatial_object=item.root.global_pose.position, target_frame=room.floor.root
        )[:3]
        floor_P_closest = np.clip(floor_P_item, bounds.lower, bounds.upper)
        return float(np.linalg.norm(floor_P_item - floor_P_closest))

    def is_held(self, *, item: IsGraspable) -> bool:
        """
        :param item: An object.
        :return: Whether the robot holds the object or what it rests on.
        """
        return (
            not self.held_bodies.isdisjoint(item.bodies)
            or self.supports.get(item) in self.held_bodies
        )

    def find_furniture(self, *, item: IsGraspable) -> HasRootBody | None:
        """
        :param item: An object.
        :return: The furniture the object is attached to, else the one of its support.
            Nothing if the support belongs to no furniture.
        """
        attached_to = self.find_parent_furniture(entity=item.root)
        if attached_to is not None:
            return attached_to
        return self.furniture_by_body.get(self.supports.get(item))

    def find_parent_furniture(
        self, *, entity: KinematicStructureEntity
    ) -> HasRootBody | None:
        """
        :param entity: A body or a region of the world.
        :return: The furniture the entity belongs or is attached to, if any.
        """
        chain = self.world.compute_chain_of_kinematic_structure_entities(
            root=self.world.root, tip=entity
        )
        return next(
            (
                self.furniture[ancestor]
                for ancestor in reversed(chain)
                if ancestor in self.furniture
            ),
            None,
        )

    def is_inside(self, *, item: IsGraspable, furniture: HasRootBody | None) -> bool:
        """
        :param item: An object.
        :param furniture: The furniture the object is at, if any.
        :return: Whether the bounding box of a body of the furniture contains the center
            of the object.
        """
        if item not in self.object_boxes:
            return False
        root_P_item = self.object_boxes[item].center
        return any(
            box.contains(point=root_P_item)
            for body, box in self.furniture_boxes.items()
            if self.furniture_by_body[body] is furniture
        )
