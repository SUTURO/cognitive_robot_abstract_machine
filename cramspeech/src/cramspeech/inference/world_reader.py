"""
Reads CRAM worlds into world graphs, the maps a planner plans on.

This module needs the semantic digital twin.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import dataclass, field, replace
from functools import cached_property

import numpy as np
from krrood.entity_query_language.utils import camel_case_to_words
from semantic_digital_twin.reasoning.predicates import SupportedBy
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
from semantic_digital_twin.semantic_annotations.part_whole.relationship import (
    HasParts,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Door,
    Drawer,
    Furniture,
    Handle,
    Room,
    Sink,
    TrashCan,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.geometry import VolumetricBoundingBox
from semantic_digital_twin.world_description.world_entity import (
    Body,
    KinematicStructureEntity,
    SemanticAnnotation,
)
from typing_extensions import TYPE_CHECKING, Any, Self, TypeVar

from cramspeech.inference.exceptions import (
    NotExactlyOneRobot,
    UnknownRoomKind,
)
from cramspeech.planning_core.world import (
    HouseholdItemNode,
    ObjectNode,
    PlaceCapability,
    PlaceNode,
    RoomKind,
    RoomNode,
    WorldGraph,
    WorldSnapshot,
)

if TYPE_CHECKING:
    from krrood_spatial_math.spatial_types import Point3Dimensional


# %% types of rooms and household items
def type_name_to_room_kind(*, type_name: str) -> RoomKind:
    """
    :param type_name: The name of a room type in camel case, such as ``LivingRoom``.
    :return: The kind of the room.
    :raises UnknownRoomKind: If no kind has this name.
    """
    words = camel_case_to_words(type_name)
    for kind in RoomKind:
        if kind == words:
            return kind
    raise UnknownRoomKind(type_name=type_name)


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
TItemNode = TypeVar("TItemNode", bound=HouseholdItemNode)
"""
What a place or an object becomes in a world graph.
"""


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

    def create_item(
        self,
        *,
        node_class: type[TItemNode],
        item_type: HouseholdItemType,
        **placement: Any,
    ) -> TItemNode:
        """
        :param node_class: What the item becomes in the graph.
        :param item_type: The type of the item.
        :param placement: The fields ``node_class`` adds to :class:`HouseholdItemNode`.
        :return: The item, with an identifier of its own.
        """
        return node_class(
            identifier=self.create_identifier(label=item_type.label),
            label=item_type.label,
            category_labels=item_type.category_labels,
            **placement,
        )

    def add_room(self, *, kind: RoomKind) -> PlaceNode:
        """
        Add a room together with its floor.

        :param kind: What the room is for.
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
        place = self.create_item(
            node_class=PlaceNode,
            item_type=item_type,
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
            self.create_item(
                node_class=ObjectNode,
                item_type=item_type,
                place_identifier=place.identifier,
                is_enclosed=is_enclosed,
            )
        )

    def add_held_object(self, *, item_type: HouseholdItemType) -> None:
        """
        :param item_type: The type of an object in the hands of the robot.
        """
        self.held_objects.append(
            self.create_item(node_class=HouseholdItemNode, item_type=item_type)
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

    .. warning:: Create a new reader after the world changed. Only whether furniture
        stands open is read anew every time.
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

    @cached_property
    def parts(self) -> frozenset[SemanticAnnotation]:
        """
        The doors, drawers and other parts of furniture and objects.

        A sink is not one of them, since people name it apart from its counter top.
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
        left out, since it has no position.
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
    def objects_by_body(self) -> dict[Body, IsGraspable]:
        """
        The object each body of an object belongs to.
        """
        return {body: item for item in self.objects for body in item.bodies}

    @cached_property
    def object_centers(self) -> dict[IsGraspable, Point3Dimensional]:
        """
        The center of the bounding box of each object with geometry, in the frame of the
        world root.
        """
        return {
            item: self.world.transform(
                spatial_object=item.bounding_box_collection_in_frame(
                    reference_frame=item.root
                )
                .bounding_box()
                .center,
                target_frame=self.world.root,
            )
            for item in self.objects
            if item.bodies_with_collision
        }

    @cached_property
    def bodies_below(self) -> dict[IsGraspable, list[Body]]:
        """
        The bodies straight below the center of each object with geometry, the closest
        first.
        """
        items = list(self.object_centers)
        if not items:
            return {}
        origins = np.array(
            [self.object_centers[item].to_np()[:3] for item in items]
        ).reshape(-1, 3)
        hits = self.world.ray_tracer.ray_test(
            origin_points=origins,
            target_points=origins - np.array([0.0, 0.0, 1.0]),
            multiple_hits=True,
        )
        bodies_below: dict[IsGraspable, list[Body]] = {item: [] for item in items}
        for hit_index in np.argsort(-hits.hit_points[:, 2]):
            bodies_below[items[hits.ray_indices[hit_index]]].append(
                hits.bodies[hit_index]
            )
        return bodies_below

    @cached_property
    def end_effector_roots(self) -> frozenset[KinematicStructureEntity]:
        """
        The roots of the grippers and other end effectors of all robots.
        """
        return frozenset(
            end_effector.root
            for end_effector in self.world.get_semantic_annotations_by_type(
                semantic_annotation_type=EndEffector
            )
        )

    @cached_property
    def furniture_by_body(self) -> dict[Body, HasRootBody]:
        """
        The furniture each body with geometry belongs to, without the bodies of objects.
        """
        furniture_by_body = {
            body: self.find_parent_furniture(entity=body)
            for body in self.world.bodies_with_collision
            if body not in self.objects_by_body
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

    def read_snapshot(self) -> WorldSnapshot:
        """
        :return: The graph of the world, with the room the robot is
            in and the furniture that stands open.
        :raises UnknownRoomKind: If the world has a room of no known kind.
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
                if any(self.is_open(closure=closure) for closure in closures)
            ),
        )

    def is_open(self, *, closure: Door | Drawer) -> bool:
        """
        :param closure: A door or a drawer, which is closed where its joint stands at
            zero, whichever way it opens.
        :return: Whether it stands almost fully open. One that cannot move, or whose
            joint has no limits, does not.
        """
        joint = closure.movable_joint
        if joint is None:
            return False
        limits = (joint.dof.limits.lower.position, joint.dof.limits.upper.position)
        if None in limits:
            return False
        travel = max(abs(limit) for limit in limits)
        return travel > 0 and abs(joint.position) >= self.minimum_opening_ratio * travel

    def read_world(self) -> ReadWorld:
        """
        :return: The rooms, places and objects of the world.
        :raises UnknownRoomKind: If the world has a room of no known kind.
        """
        builder = WorldGraphBuilder()
        floors: dict[Room | None, PlaceNode] = {
            room: builder.add_room(
                kind=type_name_to_room_kind(type_name=type(room).__name__)
            )
            for room in self.world.get_semantic_annotations_by_type(
                semantic_annotation_type=Room
            )
        }
        if not floors:
            floors[None] = builder.add_room(kind=RoomKind.APARTMENT)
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
                and furniture in self.find_enclosing_furniture(item=item),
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
        position = self.world.transform(
            spatial_object=item.root.global_pose.position,
            target_frame=room.floor.root,
        ).to_np()[:3]
        closest_point = np.clip(position, bounds.lower, bounds.upper)
        return float(np.linalg.norm(position - closest_point))

    def is_held(self, *, item: IsGraspable) -> bool:
        """
        :param item: An object.
        :return: Whether the object hangs below a gripper of a robot.
        """
        return not self.end_effector_roots.isdisjoint(
            self.world.compute_chain_of_kinematic_structure_entities(
                root=self.world.root, tip=item.root
            )
        )

    def find_furniture(
        self, *, item: IsGraspable, ignored_items: frozenset[IsGraspable] = frozenset()
    ) -> HasRootBody | None:
        """
        :param item: An object.
        :param ignored_items: The objects that are where this object is, so that it
            cannot be where they are.
        :return: The furniture the object is attached to, else the smallest one around
            it, else the one it rests on, directly or on top of other objects, else the
            one it would land on. Nothing if it is at no furniture.
        """
        attached_to = self.find_parent_furniture(entity=item.root)
        if attached_to is not None:
            return attached_to
        enclosing_furniture = self.find_enclosing_furniture(item=item)
        if enclosing_furniture:
            return enclosing_furniture[0]
        for body, furniture in self.furniture_by_body.items():
            if self.is_supported(item=item, body=body):
                return furniture
        items_at_this_place = ignored_items | {item}
        for other in self.objects:
            if other not in items_at_this_place and any(
                self.is_supported(item=item, body=body)
                for body in other.bodies_with_collision
            ):
                return self.find_furniture(
                    item=other, ignored_items=items_at_this_place
                )
        return self.find_landing_furniture(item=item, ignored_items=items_at_this_place)

    def find_landing_furniture(
        self, *, item: IsGraspable, ignored_items: frozenset[IsGraspable]
    ) -> HasRootBody | None:
        """
        :param item: An object that rests on nothing, such as one that perception placed
            a little above a table.
        :param ignored_items: Objects it falls through, itself included.
        :return: The furniture the object would land on if it fell straight down,
            directly or on top of an object with a lower center. It also falls through
            objects whose center is not lower. Nothing if it would land on any other
            body first.
        """
        for body in self.bodies_below.get(item, ()):
            if body in self.furniture_by_body:
                return self.furniture_by_body[body]
            lower_item = self.objects_by_body.get(body)
            if lower_item is None:
                return None
            if lower_item not in ignored_items and float(
                self.object_centers[lower_item].z
            ) < float(self.object_centers[item].z):
                return self.find_furniture(item=lower_item, ignored_items=ignored_items)
        return None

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

    def find_enclosing_furniture(self, *, item: IsGraspable) -> list[HasRootBody]:
        """
        :param item: An object.
        :return: The furniture with a body whose bounding box contains the center of the
            object, the smallest one first. Nothing if the object has no geometry.
        """
        center = self.object_centers.get(item)
        if center is None:
            return []
        enclosing_bodies = [
            body
            for body, box in self.furniture_boxes.items()
            if box.contains(point=center)
        ]
        enclosing_bodies.sort(key=lambda body: self.furniture_boxes[body].volume)
        return [self.furniture_by_body[body] for body in enclosing_bodies]

    @staticmethod
    def is_supported(*, item: IsGraspable, body: Body) -> bool:
        """
        :param item: An object.
        :param body: A body that is not part of the object.
        :return: Whether the object rests on the body.
        """
        return any(
            SupportedBy(supported=item_body, supporting=body)()
            for item_body in item.bodies_with_collision
        )
