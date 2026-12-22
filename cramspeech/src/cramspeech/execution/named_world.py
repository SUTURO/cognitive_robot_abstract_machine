"""
What the names in a plan stand for in a world.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from functools import cached_property

from krrood.entity_query_language.verbalization.morphology import singular
from semantic_digital_twin.reasoning.queries import sort_annotations_by_volume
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
    Room,
    ShelfLayer,
)

from cramspeech.inference.world_reader import (
    HouseholdItemType,
    ReadWorld,
    WorldGraphReader,
)
from cramspeech.planning_core.plan_language import ObjectSuperlative
from cramspeech.planning_core.world import HouseholdItemNode, ObjectNode, PlaceNode


# %% rooms, furniture and objects by name
@dataclass(kw_only=True)
class NamedWorld(WorldGraphReader):
    """
    Finds the rooms, furniture and objects that the names in a plan stand for.

    The plan has to be written for the snapshot that a named world reads, which names
    furniture after its body, such as ``coffee_table_1`` instead of ``table_2``.
    """

    # %% names
    @cached_property
    def named_entities(self) -> ReadWorld:
        """
        The rooms, places and objects under the names that plans use.
        """
        return self.read_world()

    @cached_property
    def places(self) -> dict[str, PlaceNode]:
        """
        The floors and the furniture by their identifiers.
        """
        return {
            place.identifier: place for place in self.named_entities.world_graph.places
        }

    @cached_property
    def locations(self) -> dict[str, Room | HasRootBody]:
        """
        The rooms and the furniture by their identifiers.

        The identifier of a floor stands for its room.
        """
        rooms = {
            identifier: room
            for room, floor in self.named_entities.floors.items()
            for identifier in (floor.room_identifier, floor.identifier)
        }
        return rooms | {
            place.identifier: furniture
            for furniture, place in self.named_entities.furniture_places.items()
        }

    @cached_property
    def item_nodes(self) -> dict[IsGraspable, HouseholdItemNode]:
        """
        The names of each object.
        """
        held = [item for item in self.objects if self.is_held(item=item)]
        standing = [item for item in self.objects if item not in held]
        graph = self.named_entities.world_graph
        return dict(zip(standing, graph.objects)) | dict(zip(held, graph.held_objects))

    def read_furniture_type(self, *, furniture: HasRootBody) -> HouseholdItemType:
        """
        Differs from :meth:`WorldGraphReader.read_furniture_type` in the label, which is
        the name of the body, while the words for the class become the first category.
        """
        item_type = super().read_furniture_type(furniture=furniture)
        return replace(
            item_type,
            label=furniture.root.name.name.replace("_", " "),
            category_labels=(item_type.label, *item_type.category_labels),
        )

    # %% what a name stands for
    def is_held(self, *, item: IsGraspable) -> bool:
        """
        :param item: An object.
        :return: Whether the robot has the object in its hand.
        """
        return not self.held_bodies.isdisjoint(item.bodies)

    def get_room(self, *, identifier: str) -> Room:
        """
        :param identifier: The identifier of a room or a place.
        :return: The room, or the one the place is in.
        """
        if identifier in self.places:
            return self.locations[self.places[identifier].room_identifier]
        return self.locations[identifier]

    def is_called(self, *, item: IsGraspable, words: str) -> bool:
        """
        :param item: An object.
        :param words: What a plan calls an object, also in the plural.
        :return: Whether the words name the object.
        """
        name = words.casefold()
        return not self.item_nodes[item].names.isdisjoint({name, singular(name)})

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
        matches = [
            item
            for item, node in self.item_nodes.items()
            if isinstance(node, ObjectNode)
            and location_identifier
            in (
                node.place_identifier,
                self.places[node.place_identifier].room_identifier,
            )
            and self.is_called(item=item, words=words)
        ]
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
        :return: Where things can stand on the furniture or in it, which for a cabinet
            with boards are the boards. In a room only on furniture that is no case.
        """
        location = self.locations[identifier]
        if not isinstance(location, Room):
            return self.find_furniture_surfaces(furniture=location)
        return [
            surface
            for furniture in self.named_entities.furniture_places
            if not isinstance(furniture, HasCaseAsRootBody)
            and self.find_room(item=furniture) is location
            for surface in self.find_furniture_surfaces(furniture=furniture)
        ]

    def find_surface_under(
        self, *, item: IsGraspable, identifier: str
    ) -> HasSupportingSurface | None:
        """
        :param item: An object on the furniture or in it.
        :param identifier: The identifier of the furniture.
        :return: The highest surface of the furniture below the middle of the object, or
            nothing if there is none.
        """
        height = float(self.object_boxes[item].center.z)
        return max(
            (
                surface
                for surface in self.find_surfaces(identifier=identifier)
                if float(surface.root.global_pose.z) < height
            ),
            key=lambda surface: float(surface.root.global_pose.z),
            default=None,
        )

    @staticmethod
    def find_furniture_surfaces(
        *, furniture: HasRootBody
    ) -> list[HasSupportingSurface]:
        """
        :param furniture: A piece of furniture.
        :return: Its boards if it is a case with boards, else its counter top or itself,
            or nothing if nothing can stand on it.
        """
        if isinstance(furniture, HasCaseAsRootBody):
            return furniture.get_objects_of_type(object_type=ShelfLayer) or [furniture]
        if isinstance(furniture, HasCounterTop) and furniture.counter_top is not None:
            return [furniture.counter_top]
        return [furniture] if isinstance(furniture, HasSupportingSurface) else []

    # %% doors and drawers
    def find_closures(self, *, identifier: str) -> list[Door | Drawer]:
        """
        :param identifier: The identifier of a room or a place.
        :return: The doors and then the drawers of the place that move and have a handle.
        """
        closures = self.furniture_closures.get(self.locations[identifier], [])
        return sorted(
            (
                closure
                for closure in closures
                if closure.handle is not None and closure.movable_joint is not None
            ),
            key=lambda closure: isinstance(closure, Drawer),
        )

    def is_open(self, *, closure: Door | Drawer) -> bool:
        """
        :param closure: A door or a drawer that moves.
        :return: Whether it stands almost fully open.
        """
        return closure.opening_ratio >= self.minimum_opening_ratio

    def is_closed(self, *, identifier: str) -> bool:
        """
        :param identifier: The identifier of a room or a place.
        :return: Whether the place can be opened and nothing of it stands almost fully
            open.
        """
        closures = self.find_closures(identifier=identifier)
        return bool(closures) and not any(
            self.is_open(closure=closure) for closure in closures
        )
