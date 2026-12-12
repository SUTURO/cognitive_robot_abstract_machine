"""
What the plan needs to know from the robot's perception.

Sedef's part: implement :class:`Perception` with RoboKudo and the shelf ontology.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from enum import StrEnum

from semantic_digital_twin.semantic_annotations.semantic_annotations import ShelfLayer
from typing_extensions import TYPE_CHECKING

from m1.scene import ChallengeObject, KitchenScene

if TYPE_CHECKING:
    from semantic_digital_twin.semantic_annotations.mixins import HasRootBody
    from semantic_digital_twin.world import World

# %% what the robot has seen


@dataclass(kw_only=True)
class SurfaceObservation:
    """
    What the robot saw when it looked at one table or shelf layer.
    """

    seen_objects: list[ChallengeObject]
    """
    The objects standing on the surface; empty if there is none.
    """

    description: str
    """
    The English sentence the robot says about :attr:`seen_objects`, such as *I see a
    fanta on the left.*
    """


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


@dataclass(kw_only=True)
class ShelfLayerChoice:
    """
    The shelf layer an object goes onto, and why.
    """

    layer: ShelfLayer
    """
    The shelf layer.
    """

    description: str
    """
    The English sentence the robot says right before it puts the object there, such as
    *I will put the fanta on shelf 3, because the cola is there.*, with shelf 1 at the
    top.
    """


# %% the interface


class Perception(ABC):
    """
    What the robot sees, and which shelf layer suits an object.
    """

    @abstractmethod
    def see_objects(self, *, surface: HasRootBody) -> SurfaceObservation:
        """
        Moves each object it sees to where it stands in the world model, for the robot
        to pick it up there. Says nothing itself: the plan has the robot say the
        description, and only the first time it looks at ``surface``.

        :param surface: The table or shelf layer the robot's camera already looks at.
        :return: What stands on ``surface``, and the sentence about it.
        """

    @abstractmethod
    def choose_shelf_layer(
        self,
        *,
        stored_object: ChallengeObject,
        layer_contents: list[ShelfLayerContents],
    ) -> ShelfLayerChoice:
        """
        :param stored_object: The object the robot puts away.
        :param layer_contents: What stands on each shelf layer, from the top down, at
            least one.
        :return: The layer whose objects are related to ``stored_object``, else an empty
            one, and the sentence saying why.
        """


# %% the placeholder


class SurfaceDescription(StrEnum):
    """
    The sentences about a surface, with the spoken names of the objects and the surface
    left open.
    """

    SEEING_OBJECTS = "On {surface}, I see the {objects}."
    SEEING_NOTHING = "On {surface}, I see nothing."
    CHOOSING_RELATED = (
        "I will put the {object} on {surface}, because the {related_object} is there."
    )
    CHOOSING_EMPTY = "I will put the {object} on {surface}, because it is empty."
    CHOOSING_LEAST_FULL = (
        "I will put the {object} on {surface}, because it has the most space."
    )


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

    def see_objects(self, *, surface: HasRootBody) -> SurfaceObservation:
        seen_objects = [
            challenge_object
            for challenge_object in ChallengeObject
            if self.world.is_kinematic_structure_entity_in_world_by_name(
                challenge_object
            )
            and self.is_standing_on(challenge_object=challenge_object, surface=surface)
        ]
        description = (
            SurfaceDescription.SEEING_OBJECTS
            if seen_objects
            else SurfaceDescription.SEEING_NOTHING
        )
        return SurfaceObservation(
            seen_objects=seen_objects,
            description=description.format(
                surface=self.find_spoken_name(surface=surface),
                objects=" and the ".join(
                    seen_object.spoken_name for seen_object in seen_objects
                ),
            ),
        )

    def find_spoken_name(self, *, surface: HasRootBody) -> str:
        """
        :param surface: A table or a shelf layer of the cupboard.
        :return: The surface as the robot says it, such as "the dining table" or, with
            shelf 1 at the top, "shelf 3".
        """
        if not isinstance(surface, ShelfLayer):
            return f"the {surface.name.name.replace('_', ' ')}"
        layers = KitchenScene.find_shelf_layers(world=self.world)
        return f"shelf {len(layers) - layers.index(surface)}"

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
    ) -> ShelfLayerChoice:
        for contents in layer_contents:
            related_object = self.find_related_object(
                stored_object=stored_object, contents=contents
            )
            if related_object is not None:
                return ShelfLayerChoice(
                    layer=contents.layer,
                    description=SurfaceDescription.CHOOSING_RELATED.format(
                        object=stored_object.spoken_name,
                        surface=self.find_spoken_name(surface=contents.layer),
                        related_object=related_object.spoken_name,
                    ),
                )
        least_full = min(
            layer_contents, key=lambda contents: len(contents.seen_objects)
        )
        description = (
            SurfaceDescription.CHOOSING_LEAST_FULL
            if least_full.seen_objects
            else SurfaceDescription.CHOOSING_EMPTY
        )
        return ShelfLayerChoice(
            layer=least_full.layer,
            description=description.format(
                object=stored_object.spoken_name,
                surface=self.find_spoken_name(surface=least_full.layer),
            ),
        )

    def find_related_object(
        self, *, stored_object: ChallengeObject, contents: ShelfLayerContents
    ) -> ChallengeObject | None:
        """
        :param stored_object: The object the robot puts away.
        :param contents: What stands on one shelf layer.
        :return: The first object on the layer of the same category as
            ``stored_object``; ``None`` if there is none.
        """
        stored_category = type(
            self.world.get_semantic_annotation_by_name(stored_object)
        )
        return next(
            (
                seen_object
                for seen_object in contents.seen_objects
                if isinstance(
                    self.world.get_semantic_annotation_by_name(seen_object),
                    stored_category,
                )
            ),
            None,
        )
