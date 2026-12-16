"""
What the plan needs to know from the robot's perception: what stands on a table or shelf
layer, the sentence about it, and the shelf layer an object goes onto.

The perception only words the sentences; the plan has the robot say them.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum, StrEnum

from coraplex.perception import RoboKudoQuerying
from robokudo_msgs.msg import ObjectDesignator
from semantic_digital_twin.semantic_annotations.semantic_annotations import ShelfLayer
from semantic_digital_twin.world_description.world_entity import (
    KinematicStructureEntity,
)
from typing_extensions import TYPE_CHECKING

from m1.scene import ChallengeObject, KitchenScene
from perception.seen_objects import SeenObjectPose
from perception.shelf_ontology import (
    DetectedObjectCategory,
    ShelfMatch,
    ShelfNeighbour,
)
from perception.surfaces import HorizontalRegion, LocatedObject
from perception.robokudo_pipeline.textured_objects import TexturedObject

if TYPE_CHECKING:
    from semantic_digital_twin.semantic_annotations.mixins import HasRootBody
    from semantic_digital_twin.world import World
    from semantic_digital_twin.world_description.geometry import AxisAlignedBox

# %% what the robot has seen


@dataclass(kw_only=True)
class SurfaceObservation:
    """
    What the robot saw when it looked at one table or shelf layer.
    """

    seen_objects: list[ChallengeObject]
    """
    The objects of the challenge standing on the surface; empty if there is none.
    """

    description: str
    """
    The English sentence the robot says about every object it saw on the surface, such
    as *On the dining table, I see a soda fanta can zero on the left.*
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
    *I will put the fanta on shelf 2, next to the cola, because both are drinks.*, with
    shelf 1 at the top.
    """


# %% the interface


@dataclass(kw_only=True)
class Perception(ABC):
    """
    What the robot sees, and which shelf layer suits an object.
    """

    world: World
    """
    The world the robot acts in, whose objects the perception reports.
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
    def find_shelf_neighbours(
        self, *, contents: ShelfLayerContents
    ) -> list[ShelfNeighbour]:
        """
        :param contents: What the robot saw on one shelf layer.
        :return: Every object the robot saw on the layer, with its class in the
            ontology.
        """

    def choose_shelf_layer(
        self,
        *,
        stored_object: ChallengeObject,
        layer_contents: list[ShelfLayerContents],
    ) -> ShelfLayerChoice:
        """
        :param stored_object: The object the robot puts away.
        :param layer_contents: What stands on each shelf layer, at least one.
        :return: The layer :meth:`~perception.shelf_ontology.ShelfMatch.select_best`
            chooses for ``stored_object``, and the sentence saying why.
        """
        stored_category = type(
            self.world.get_semantic_annotation_by_name(stored_object)
        )
        layers = {
            self.find_shelf_number(layer=contents.layer): contents.layer
            for contents in layer_contents
        }
        best = ShelfMatch.select_best(
            matches=[
                ShelfMatch.from_neighbours(
                    shelf_number=self.find_shelf_number(layer=contents.layer),
                    neighbours=self.find_shelf_neighbours(contents=contents),
                    stored_category=stored_category,
                )
                for contents in layer_contents
            ]
        )
        return ShelfLayerChoice(
            layer=layers[best.shelf_number],
            description=best.explain_choice(
                stored_spoken_name=stored_object.spoken_name
            ),
        )

    def find_shelf_number(self, *, layer: ShelfLayer) -> int:
        """
        :param layer: A shelf layer of the cupboard.
        :return: Which shelf layer it is, counted from 1 at the top.
        """
        layers = KitchenScene.find_shelf_layers(world=self.world)
        return len(layers) - layers.index(layer)

    def find_spoken_name(self, *, surface: HasRootBody) -> str:
        """
        :param surface: A table or a shelf layer of the cupboard.
        :return: The surface as the robot says it, such as "the dining table" or, with
            shelf 1 at the top, "shelf 3".
        """
        if isinstance(surface, ShelfLayer):
            return f"shelf {self.find_shelf_number(layer=surface)}"
        return f"the {surface.name.name.replace('_', ' ')}"


class SurfaceDescription(StrEnum):
    """
    The sentences about a surface, with the spoken names of the objects and the surface
    left open.
    """

    SEEING_OBJECTS = "On {surface}, I see {objects}."
    SEEING_NOTHING = "On {surface}, I see nothing."


# %% the robot's camera


@dataclass(kw_only=True, frozen=True)
class DetectedChallengeObject:
    """
    An object of the challenge and the classes the YOLO model detects it as.
    """

    challenge_object: ChallengeObject
    """
    The object of the challenge.
    """

    class_names: tuple[str, ...]
    """
    The classes the YOLO model detects the object as.
    """


class ChallengeObjectClassNames(Enum):
    """
    The classes of the YOLO model each object of the challenge is detected as.
    """

    CEREAL = DetectedChallengeObject(
        challenge_object=ChallengeObject.CEREAL,
        class_names=(TexturedObject.MUESLI_VITALIS_BOX_NUTMIX,),
    )
    MAYONNAISE = DetectedChallengeObject(
        challenge_object=ChallengeObject.MAYONNAISE,
        class_names=(TexturedObject.MAYONNAISE_REMIA_BOTTLE,),
    )
    FANTA = DetectedChallengeObject(
        challenge_object=ChallengeObject.FANTA,
        class_names=(TexturedObject.SODA_FANTA_CAN_ZERO,),
    )
    CHIPS = DetectedChallengeObject(
        challenge_object=ChallengeObject.CHIPS,
        class_names=(TexturedObject.CHIPS_STACKED_CAN_ORIGINAL,),
    )
    SOUP = DetectedChallengeObject(
        challenge_object=ChallengeObject.SOUP,
        class_names=(TexturedObject.TOMATOSOUP_CAMPBELLI_CAN,),
    )
    COLA = DetectedChallengeObject(
        challenge_object=ChallengeObject.COLA,
        class_names=("soda_cocacocla_can_zero",),
    )
    DISHWASHER_TAB = DetectedChallengeObject(
        challenge_object=ChallengeObject.DISHWASHER_TAB,
        class_names=(TexturedObject.DISHWASHERTAB,),
    )

    @classmethod
    def find_challenge_object(cls, *, class_name: str) -> ChallengeObject | None:
        """
        :param class_name: A class the YOLO model detects.
        :return: The object of the challenge detected as ``class_name``; ``None`` if it
            is none of them.
        """
        return next(
            (
                member.value.challenge_object
                for member in cls
                if class_name in member.value.class_names
            ),
            None,
        )


@dataclass(kw_only=True)
class CameraPerception(Perception):
    """
    Sees through the robot's head camera, asking a running RoboKudo pipeline what stands
    before it.
    """

    querying: RoboKudoQuerying
    """
    How RoboKudo is asked.
    """

    robot_base: KinematicStructureEntity
    """
    The root of the robot, from whose view an object stands on the left or the right; an
    object hanging below it is held by the robot.
    """

    contact_tolerance: float = 0.03
    """
    How far below the top of a surface the center of an object RoboKudo posed may lie
    and still count as standing on it, in meters.
    """

    tallest_object_height: float = 0.35
    """
    How high the tallest object stands, in meters; an object whose center lies higher
    above a surface stands on another one.
    """

    shelf_neighbours: dict[HasRootBody, list[ShelfNeighbour]] = field(
        default_factory=dict
    )
    """
    The objects the robot saw on each surface the last time it looked at it.
    """

    def see_objects(self, *, surface: HasRootBody) -> SurfaceObservation:
        surface_box = surface.root.collision.as_bounding_box_collection_in_frame(
            self.robot_base
        ).bounding_box()
        designators = self.querying.ask(ObjectDesignator())
        seen_object_poses = SeenObjectPose.from_designators(
            world=self.world,
            designators=designators,
            robot_base=self.robot_base,
        )
        # Temporary diagnostics: where the objects YOLO detects get lost; remove after.
        logger = self.querying.ros_node.get_logger()
        logger.info(
            f"[see_objects] {surface.name.name}: RoboKudo answered "
            f"{len(designators)} objects, {len(seen_object_poses)} with a pose: "
            + ", ".join(
                f"{designator.type} (frame: "
                f"{designator.pose[0].header.frame_id if designator.pose else 'no pose'})"
                for designator in designators
            )
        )
        logger.info(
            f"[see_objects] {surface.name.name} in the frame of "
            f"{self.robot_base.name.name}: x {surface_box.min_x:.3f}..{surface_box.max_x:.3f},"
            f" y {surface_box.min_y:.3f}..{surface_box.max_y:.3f}, top "
            f"{surface_box.max_z:.3f}, objects counted with center z "
            f"{surface_box.max_z - self.contact_tolerance:.3f}.."
            f"{surface_box.max_z + self.tallest_object_height:.3f}"
        )
        for seen_object_pose in seen_object_poses:
            position = seen_object_pose.robot_T_object.position.to_np()[:3]
            logger.info(
                f"[see_objects]   {seen_object_pose.class_name} at x {position[0]:.3f},"
                f" y {position[1]:.3f}, z {position[2]:.3f}: on the surface "
                f"{self.is_standing_on(seen_object_pose=seen_object_pose, surface_box=surface_box)}"
                f", challenge object "
                f"{ChallengeObjectClassNames.find_challenge_object(class_name=seen_object_pose.class_name)}"
            )
        poses_on_surface_from_left = SeenObjectPose.sort_from_left(
            seen_object_poses=[
                seen_object_pose
                for seen_object_pose in seen_object_poses
                if self.is_standing_on(
                    seen_object_pose=seen_object_pose, surface_box=surface_box
                )
            ]
        )
        self.shelf_neighbours[surface] = [
            ShelfNeighbour(
                spoken_name=LocatedObject.to_spoken_name(
                    class_name=seen_object_pose.class_name
                ),
                category=DetectedObjectCategory.categorize(
                    class_name=seen_object_pose.class_name
                ),
            )
            for seen_object_pose in poses_on_surface_from_left
        ]
        return SurfaceObservation(
            seen_objects=self.move_challenge_objects(
                seen_object_poses=poses_on_surface_from_left,
                surface_top=float(surface_box.max_z),
            ),
            description=self.describe_surface(
                surface=surface,
                located_objects=[
                    LocatedObject(
                        class_name=seen_object_pose.class_name,
                        region=HorizontalRegion.from_horizontal_fraction(
                            horizontal_fraction=float(
                                (
                                    surface_box.max_y
                                    - float(seen_object_pose.robot_T_object.y)
                                )
                                / (surface_box.max_y - surface_box.min_y)
                            )
                        ),
                    )
                    for seen_object_pose in poses_on_surface_from_left
                ],
            ),
        )

    def is_standing_on(
        self, *, seen_object_pose: SeenObjectPose, surface_box: AxisAlignedBox
    ) -> bool:
        """
        :param seen_object_pose: An object RoboKudo posed.
        :param surface_box: The box around a surface, in the frame of
            :attr:`robot_base`.
        :return: Whether the object's center lies above the top of the surface, at most
            :attr:`tallest_object_height` above it.
        """
        x, y, z = (
            float(coordinate)
            for coordinate in seen_object_pose.robot_T_object.position.to_np()[:3]
        )
        return (
            surface_box.min_x <= x <= surface_box.max_x
            and surface_box.min_y <= y <= surface_box.max_y
            and surface_box.max_z - self.contact_tolerance
            <= z
            <= surface_box.max_z + self.tallest_object_height
        )

    def move_challenge_objects(
        self, *, seen_object_poses: list[SeenObjectPose], surface_top: float
    ) -> list[ChallengeObject]:
        """
        Moves each object of the challenge among ``seen_object_poses`` to where it was
        seen, upright with its bottom on the surface, unless the robot holds it.

        :param seen_object_poses: The objects RoboKudo posed on the surface.
        :param surface_top: How high above :attr:`robot_base` the top of the surface
            lies, in meters.
        :return: The objects of the challenge among ``seen_object_poses`` that the robot
            does not hold.
        """
        robot_bodies = self.world.get_kinematic_structure_entities_of_branch(
            self.robot_base
        )
        seen_objects = []
        for seen_object_pose in seen_object_poses:
            challenge_object = ChallengeObjectClassNames.find_challenge_object(
                class_name=seen_object_pose.class_name
            )
            if challenge_object is None:
                continue
            body = self.world.get_semantic_annotation_by_name(challenge_object).root
            if body in robot_bodies:
                # Temporary diagnostics; remove after.
                self.querying.ros_node.get_logger().info(
                    f"[see_objects]   {challenge_object} left out as held: it hangs "
                    f"below {self.robot_base.name.name}, on "
                    f"{body.parent_connection.parent.name.name}"
                )
                continue
            body_bottom = (
                body.collision.as_bounding_box_collection_in_frame(body)
                .bounding_box()
                .min_z
            )
            connection = body.parent_connection
            connection.origin = self.world.transform(
                seen_object_pose.compute_upright_pose(
                    origin_height=surface_top - float(body_bottom)
                ),
                connection.parent,
            ).homogeneous_matrix
            seen_objects.append(challenge_object)
        return seen_objects

    def describe_surface(
        self, *, surface: HasRootBody, located_objects: list[LocatedObject]
    ) -> str:
        """
        :param surface: The table or shelf layer the robot looked at.
        :param located_objects: The objects on ``surface``, from left to right.
        :return: The sentence naming the objects on ``surface`` and where they stand.
        """
        spoken_surface = self.find_spoken_name(surface=surface)
        if not located_objects:
            return SurfaceDescription.SEEING_NOTHING.format(surface=spoken_surface)
        return SurfaceDescription.SEEING_OBJECTS.format(
            surface=spoken_surface,
            objects=LocatedObject.join_descriptions(located_objects=located_objects),
        )

    def find_shelf_neighbours(
        self, *, contents: ShelfLayerContents
    ) -> list[ShelfNeighbour]:
        return self.shelf_neighbours[contents.layer]


# %% the placeholder


@dataclass(kw_only=True)
class WorldModelPerception(Perception):
    """
    Stands in for the robot's perception: it knows the objects from the world model,
    without looking at them.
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
                objects=" and ".join(
                    f"the {seen_object.spoken_name}" for seen_object in seen_objects
                ),
            ),
        )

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

    def find_shelf_neighbours(
        self, *, contents: ShelfLayerContents
    ) -> list[ShelfNeighbour]:
        return [
            ShelfNeighbour(
                spoken_name=seen_object.spoken_name,
                category=type(self.world.get_semantic_annotation_by_name(seen_object)),
            )
            for seen_object in contents.seen_objects
        ]
