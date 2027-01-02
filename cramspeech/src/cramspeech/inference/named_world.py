"""
Maps planner identifiers to live semantic annotations of a CRAM world using one naming
scheme across rooms, floors, furniture and graspable objects.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
from enum import StrEnum

from krrood.entity_query_language.utils import camel_case_to_words
from krrood.patterns.classproperty import classproperty
from semantic_digital_twin.reasoning.queries import (
    find_the_room_of_an_object,
    find_top_level_furniture,
)
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.semantic_annotations import semantic_annotations
from semantic_digital_twin.semantic_annotations.mixins import (
    HasMovableJoint,
    HasRootBody,
    HasSeatPlaces,
    HasSupportingSurface,
    IsGraspable,
)
from semantic_digital_twin.semantic_annotations.part_whole.furniture_parts import (
    HasCounterTop,
)
from semantic_digital_twin.semantic_annotations.part_whole.relationship import HasParts
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Door,
    Floor,
    Furniture,
    Handle,
    Room,
    RoomWithWallsAndDoors,
    Sink,
    TrashCan,
)
from typing_extensions import TYPE_CHECKING

from cramspeech.inference.exceptions import NotExactlyOneRobot, RobotNotInAnyRoom

if TYPE_CHECKING:
    from semantic_digital_twin.world import World
    from semantic_digital_twin.world_description.world_entity import (
        SemanticAnnotation,
    )

type NamedAnnotation = Room | Floor | HasRootBody | IsGraspable


# %% vocabulary
class PlaceCapability(StrEnum):
    """
    What a place can be used for.
    """

    OPENABLE = "openable"
    """
    It has doors or drawers, which hide what is inside while they are closed.
    """

    SUPPORTING_SURFACE = "supporting_surface"
    """
    Objects can be put on top of it.
    """

    SEAT = "seat"
    """
    A person can sit on it.
    """

    BED = "bed"
    """
    A person can lie on it.
    """

    TRASH_RECEPTACLE = "trash_receptacle"
    """
    Trash is thrown into it.
    """

    FLOOR = "floor"
    """
    It is the floor of its room, where objects lie that are at no furniture.
    """


# %% live naming adapter
@dataclass(kw_only=True)
class NamedWorld:
    """
    Assigns deterministic planner identifiers directly to live annotations of a CRAM
    world without copying the world graph.

    Rooms use their room type or class name; furniture uses its root body name with
    class names as categories; graspable objects use their class name and base classes.
    """

    world: World
    """
    The live CRAM world to name and look up annotations in.
    """

    @classproperty
    def general_object_name(cls) -> str:
        """
        The fallback word that matches every graspable object in planner queries.
        """
        return "object"

    @property
    def rooms(self) -> tuple[Room, ...]:
        """
        The room annotations currently in :attr:`world`.
        """
        return tuple(
            self.world.get_semantic_annotations_by_type(semantic_annotation_type=Room)
        )

    @property
    def furniture(self) -> tuple[HasRootBody, ...]:
        """
        Top-level furniture annotations that act as named places.
        """
        return tuple(find_top_level_furniture(world=self.world))

    @property
    def objects(self) -> tuple[IsGraspable, ...]:
        """
        Pickable objects in :attr:`world`, excluding furniture, doors, handles and
        structural parts.
        """
        parts = {
            part
            for whole in self.world.semantic_annotations
            if isinstance(whole, HasParts)
            for part in whole.parts
        }
        return tuple(
            annotation
            for annotation in self.world.get_semantic_annotations_by_type(
                semantic_annotation_type=IsGraspable
            )
            if not isinstance(annotation, (Door, Furniture, Handle))
            and annotation not in parts
        )

    def get_identifier(self, *, entity: NamedAnnotation) -> str:
        """
        :param entity: A room, floor, piece of furniture or graspable object in
            :attr:`world`.
        :return: The planner identifier for ``entity``, such as ``coffee_table_1``.
        """
        to_identifier, _ = self._identifier_maps()
        return to_identifier[entity]

    def get_entity(self, *, identifier: str) -> NamedAnnotation:
        """
        :param identifier: A planner identifier assigned by this adapter.
        :return: The live annotation in :attr:`world` named ``identifier``.
        """
        _, to_entity = self._identifier_maps()
        return to_entity[identifier]

    def get_label(self, *, entity: NamedAnnotation) -> str:
        """
        :param entity: A room, floor, piece of furniture or graspable object.
        :return: The human-readable label for ``entity``.
        """
        if isinstance(entity, Room):
            if isinstance(entity, RoomWithWallsAndDoors) and entity.room_type:
                return entity.room_type.replace("_", " ").lower()
            return camel_case_to_words(type(entity).__name__)
        if isinstance(entity, Floor):
            return PlaceCapability.FLOOR.value
        if entity in self.furniture:
            return entity.root.name.name.replace("_", " ")
        return camel_case_to_words(type(entity).__name__)

    def get_names(self, *, entity: NamedAnnotation) -> frozenset[str]:
        """
        :param entity: A room, floor, piece of furniture or graspable object.
        :return: Lowercase words that match ``entity``, including its identifier, class
            categories, and :attr:`general_object_name` for graspable objects.
        """
        label = self.get_label(entity=entity)
        identifier = self.get_identifier(entity=entity).casefold()
        if isinstance(entity, (Room, Floor)):
            return frozenset({identifier, label.casefold()})
        class_slice = (
            type(entity).__mro__
            if entity in self.furniture
            else type(entity).__mro__[1:]
        )
        categories = (
            camel_case_to_words(base.__name__).casefold()
            for base in class_slice
            if base.__module__ == semantic_annotations.__name__
        )
        extra = {self.general_object_name} if entity in self.objects else set()
        return frozenset({identifier, label.casefold(), *categories, *extra})

    def get_capabilities(
        self, *, place: HasRootBody | Floor
    ) -> frozenset[PlaceCapability]:
        """
        :param place: A floor or piece of furniture.
        :return: What ``place`` can be used for based on its CRAM mixins and closures.
        """
        if isinstance(place, Floor):
            return frozenset({PlaceCapability.FLOOR})
        if isinstance(place, TrashCan):
            return frozenset({PlaceCapability.TRASH_RECEPTACLE})
        capabilities: set[PlaceCapability] = set()
        if isinstance(place, (HasSupportingSurface, HasCounterTop)):
            capabilities.add(PlaceCapability.SUPPORTING_SURFACE)
        if isinstance(place, HasSeatPlaces):
            capabilities.add(PlaceCapability.SEAT)
        if self._contains_movable_part(annotation=place):
            capabilities.add(PlaceCapability.OPENABLE)
        return frozenset(capabilities)

    def get_robot_room_identifier(self) -> str:
        """
        :return: The planner identifier of the room the single robot stands in.
        :raises NotExactlyOneRobot: If :attr:`world` has no robot or several.
        :raises RobotNotInAnyRoom: If the robot stands outside every room floor plan.
        """
        robots = self.world.get_semantic_annotations_by_type(
            semantic_annotation_type=AbstractRobot
        )
        if len(robots) != 1:
            raise NotExactlyOneRobot(robot_count=len(robots))
        room = find_the_room_of_an_object(robots[0])
        if room is None:
            raise RobotNotInAnyRoom(robot_name=robots[0].name.name)
        return self.get_identifier(entity=room)

    def _identifier_maps(
        self,
    ) -> tuple[dict[NamedAnnotation, str], dict[str, NamedAnnotation]]:
        """
        Build forward and reverse maps between live annotations and planner identifiers.
        """
        counts: Counter[str] = Counter()
        to_identifier: dict[NamedAnnotation, str] = {}
        to_entity: dict[str, NamedAnnotation] = {}

        def register(*, item: NamedAnnotation, label: str) -> None:
            """
            Assign the next sequential identifier for ``label`` to ``item``.
            """
            counts[label] += 1
            identifier = f"{label.replace(' ', '_')}_{counts[label]}"
            to_identifier[item] = identifier
            to_entity[identifier] = item

        for room in self.rooms:
            register(item=room, label=self.get_label(entity=room))
            register(item=room.floor, label=PlaceCapability.FLOOR.value)
        for item in self.furniture:
            register(item=item, label=item.root.name.name.replace("_", " "))
        for item in self.objects:
            register(item=item, label=camel_case_to_words(type(item).__name__))
        return to_identifier, to_entity

    def _contains_movable_part(self, *, annotation: SemanticAnnotation) -> bool:
        """
        Return whether ``annotation`` is or recursively holds a movable closure part.
        """
        if isinstance(annotation, HasMovableJoint):
            return True
        if not isinstance(annotation, HasParts):
            return False
        return any(
            self._contains_movable_part(annotation=part)
            for part in annotation.parts
            if not isinstance(part, Sink)
        )
