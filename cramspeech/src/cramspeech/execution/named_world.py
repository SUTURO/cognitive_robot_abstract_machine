"""
What the names in a plan stand for in a world.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.entity_query_language.verbalization.morphology import singular
from semantic_digital_twin.reasoning.queries import (
    find_furniture_of_object,
    find_supporting_annotation,
    find_the_room_of_an_object,
    is_inside_furniture,
    is_open,
    sort_annotations_by_volume,
)
from semantic_digital_twin.reasoning.robot_predicates import is_annotation_held
from semantic_digital_twin.semantic_annotations.mixins import (
    HasCaseAsRootBody,
    HasRootBody,
    HasSupportingSurface,
    IsGraspable,
)
from semantic_digital_twin.semantic_annotations.part_whole.furniture_parts import (
    HasCounterTop,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Door,
    Drawer,
    Floor,
    Room,
    ShelfLayer,
)

from cramspeech.inference.named_world import (
    NamedWorld as InferenceNamedWorld,
    PlaceCapability,
)
from cramspeech.planning_core.plan_language import ObjectSuperlative


# %% rooms, furniture and objects by name
@dataclass(kw_only=True)
class NamedWorld(InferenceNamedWorld):
    """
    Extends :class:`cramspeech.inference.named_world.NamedWorld` with execution lookups
    for rooms, objects, surfaces and closures over a live CRAM world.
    """

    @property
    def locations(self) -> dict[str, Room | HasRootBody]:
        """
        The rooms and the furniture by their identifiers.

        The identifier of a floor stands for its room.
        """
        locations: dict[str, Room | HasRootBody] = {}
        for room in self.rooms:
            locations[self.get_identifier(entity=room)] = room
            locations[self.get_identifier(entity=room.floor)] = room
        for furniture in self.furniture:
            locations[self.get_identifier(entity=furniture)] = furniture
        return locations

    # %% what a name stands for
    def get_room(self, *, identifier: str) -> Room:
        """
        :param identifier: The identifier of a room or a place.
        :return: The room, or the one the place is in.
        """
        location = self.locations[identifier]
        if isinstance(location, Room):
            return location
        return find_the_room_of_an_object(location)

    def get_place_of_object(self, *, item: IsGraspable) -> HasRootBody | Floor | None:
        """
        :param item: A graspable object.
        :return: The top-level furniture holding ``item``, its room floor, or ``None``.
        """
        furniture = find_furniture_of_object(item=item)
        if furniture is not None:
            return furniture
        room = find_the_room_of_an_object(item)
        return room.floor if room is not None else None

    def is_object_enclosed(self, *, item: IsGraspable) -> bool:
        """
        :param item: A graspable object.
        :return: Whether ``item`` sits inside an openable piece of furniture.
        """
        furniture = find_furniture_of_object(item=item)
        return (
            furniture is not None
            and PlaceCapability.OPENABLE in self.get_capabilities(place=furniture)
            and is_inside_furniture(item=item, furniture=furniture)
        )

    def is_called(self, *, item: IsGraspable, words: str) -> bool:
        """
        :param item: An object.
        :param words: What a plan calls an object, also in the plural.
        :return: Whether the words name the object.
        """
        name = words.casefold()
        return not self.get_names(entity=item).isdisjoint({name, singular(name)})

    def find_objects(
        self,
        *,
        words: str,
        location_identifier: str,
        superlative: ObjectSuperlative | None = None,
    ) -> list[IsGraspable]:
        """
        :param words: What a plan calls an object, also in the plural.
        :param location_identifier: The room or place to look in.
        :param superlative: What the first object has to be the most of.
        :return: The objects there that the words name.
        """
        matches: list[IsGraspable] = []
        for item in self.objects:
            if is_annotation_held(item=item) or not self.is_called(
                item=item, words=words
            ):
                continue
            place = self.get_place_of_object(item=item)
            if place is None:
                continue
            place_identifiers = {self.get_identifier(entity=place)}
            room = find_the_room_of_an_object(place)
            if room is not None:
                place_identifiers.add(self.get_identifier(entity=room))
            if location_identifier in place_identifiers:
                matches.append(item)
        if superlative is None:
            return matches
        if superlative is ObjectSuperlative.THINNEST:
            return sorted(
                matches, key=lambda item: item.root.combined_mesh.extents.min()
            )
        by_volume = sort_annotations_by_volume(
            annotations=matches,
            order=superlative
            in (ObjectSuperlative.SMALLEST, ObjectSuperlative.LIGHTEST),
        )
        return list(by_volume.evaluate())

    def find_surfaces(self, *, identifier: str) -> list[HasSupportingSurface]:
        """
        :param identifier: The identifier of a room or a place.
        :return: Where things can stand on the furniture or in it, which for a case are
            only its boards. In a room only on furniture that is no case.
        """
        location = self.locations[identifier]
        if not isinstance(location, Room):
            return self.find_furniture_surfaces(furniture=location)
        return [
            surface
            for furniture in self.furniture
            if not isinstance(furniture, HasCaseAsRootBody)
            and find_the_room_of_an_object(furniture) is location
            for surface in self.find_furniture_surfaces(furniture=furniture)
        ]

    def find_surface_under(self, *, item: IsGraspable) -> HasSupportingSurface | None:
        """
        :param item: An object.
        :return: The surface the object stands on, also if it stands on a part of it
            such as a cooktop, or nothing if it stands on none.
        """
        support = find_supporting_annotation(item=item)
        if not isinstance(support, HasRootBody):
            return None
        surfaces = {
            surface.root: surface
            for surface in self.world.get_semantic_annotations_by_type(
                semantic_annotation_type=HasSupportingSurface
            )
        }
        chain = self.world.compute_chain_of_kinematic_structure_entities(
            root=self.world.root, tip=support.root
        )
        return next(
            (surfaces[body] for body in reversed(chain) if body in surfaces), None
        )

    @staticmethod
    def find_furniture_surfaces(
        *, furniture: HasRootBody
    ) -> list[HasSupportingSurface]:
        """
        :param furniture: A piece of furniture.
        :return: Its boards if it is a case, else its counter top or itself, or nothing
            if nothing can stand on it.
        """
        if isinstance(furniture, HasCaseAsRootBody):
            return furniture.get_objects_of_type(object_type=ShelfLayer)
        if isinstance(furniture, HasCounterTop) and furniture.counter_top is not None:
            return [furniture.counter_top]
        return [furniture] if isinstance(furniture, HasSupportingSurface) else []

    # %% doors and drawers
    def find_closures(self, *, identifier: str) -> list[Door | Drawer]:
        """
        :param identifier: The identifier of a room or a place.
        :return: The doors and then the drawers of the place that move and have a handle.
        """
        location = self.locations[identifier]
        closures: list[Door | Drawer] = []
        if isinstance(location, HasRootBody):
            for annotation in self.world.semantic_annotations:
                if not isinstance(annotation, (Door, Drawer)):
                    continue
                if annotation.handle is None or annotation.movable_joint is None:
                    continue
                chain = self.world.compute_chain_of_kinematic_structure_entities(
                    root=self.world.root, tip=annotation.root
                )
                if location.root in chain:
                    closures.append(annotation)
        return sorted(closures, key=lambda closure: isinstance(closure, Drawer))

    def is_closed(self, *, identifier: str) -> bool:
        """
        :param identifier: The identifier of a room or a place.
        :return: Whether the place can be opened and nothing of it stands almost fully
            open.
        """
        closures = self.find_closures(identifier=identifier)
        return bool(closures) and not any(
            is_open(annotation=closure) for closure in closures
        )
