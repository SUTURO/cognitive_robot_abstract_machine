"""
What the plan needs to know from the robot's perception.

Sedef's part: implement :class:`Perception` with RoboKudo and the shelf ontology.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

from typing_extensions import TYPE_CHECKING

from m1.scene import ChallengeObject

if TYPE_CHECKING:
    from semantic_digital_twin.semantic_annotations.mixins import HasRootBody
    from semantic_digital_twin.semantic_annotations.semantic_annotations import (
        ShelfLayer,
    )
    from semantic_digital_twin.world import World

# %% what the robot has seen


@dataclass(kw_only=True)
class ShelfLayerContents:
    """
    The objects the robot saw on one shelf layer.
    """

    layer: ShelfLayer
    """
    The shelf layer.
    """

    seen_objects: list[ChallengeObject]
    """
    The objects standing on :attr:`layer`.
    """


# %% the interface


class Perception(ABC):
    """
    What the robot sees, and which shelf layer suits an object.
    """

    @abstractmethod
    def see_objects(self, *, surface: HasRootBody) -> list[ChallengeObject]:
        """
        Moves each object it sees to where it stands in the world model, for the robot
        to pick it up there.

        :param surface: The table or shelf layer the robot's camera already looks at.
        :return: The objects standing on ``surface``; empty if there is none.
        """

    @abstractmethod
    def choose_shelf_layer(
        self,
        *,
        stored_object: ChallengeObject,
        layer_contents: list[ShelfLayerContents],
    ) -> ShelfLayer:
        """
        :param stored_object: The object the robot puts away.
        :param layer_contents: What stands on each shelf layer, from the top down, at
            least one.
        :return: The layer whose objects are related to ``stored_object``, else an empty
            one.
        """


# %% the placeholder


@dataclass(kw_only=True)
class WorldModelPerception(Perception):
    """
    Stands in for the robot's perception: it knows the objects from the world model,
    without looking at them.
    """

    world: World
    """
    The world whose objects are seen.
    """

    contact_tolerance: float = 0.02
    """
    How far the bottom of an object may be from the top of the surface it stands on, in
    meters.
    """

    def see_objects(self, *, surface: HasRootBody) -> list[ChallengeObject]:
        return [
            challenge_object
            for challenge_object in ChallengeObject
            if self.world.is_kinematic_structure_entity_in_world_by_name(
                challenge_object
            )
            and self.is_standing_on(challenge_object=challenge_object, surface=surface)
        ]

    def is_standing_on(
        self, *, challenge_object: ChallengeObject, surface: HasRootBody
    ) -> bool:
        """
        :param challenge_object: An object in :attr:`world`.
        :param surface: The table or shelf layer.
        :return: Whether the object's bottom touches the top of ``surface`` and its
            middle lies within the outline of that top.
        """
        object_box, surface_box = [
            annotation.root.collision.as_bounding_box_collection_in_frame(
                self.world.root
            ).bounding_box()
            for annotation in (
                self.world.get_semantic_annotation_by_name(challenge_object),
                surface,
            )
        ]
        return (
            abs(object_box.min_z - surface_box.max_z) <= self.contact_tolerance
            and surface_box.min_x
            <= (object_box.min_x + object_box.max_x) / 2
            <= surface_box.max_x
            and surface_box.min_y
            <= (object_box.min_y + object_box.max_y) / 2
            <= surface_box.max_y
        )

    def choose_shelf_layer(
        self,
        *,
        stored_object: ChallengeObject,
        layer_contents: list[ShelfLayerContents],
    ) -> ShelfLayer:
        stored_category = type(
            self.world.get_semantic_annotation_by_name(stored_object)
        )
        best_contents = max(
            layer_contents,
            key=lambda contents: (
                any(
                    isinstance(
                        self.world.get_semantic_annotation_by_name(seen_object),
                        stored_category,
                    )
                    for seen_object in contents.seen_objects
                ),
                -len(contents.seen_objects),
            ),
        )
        return best_contents.layer
