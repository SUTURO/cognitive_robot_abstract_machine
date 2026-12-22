"""
Tests of what the robot of milestone 1 sees, with RoboKudo mocked, and of the shelf
layer it chooses for an object.

Run it from the ``suturo_pick_and_place_challenge`` folder, with ROS 2 and the ROS
workspace sourced::

    python -m pytest m1/tests/robot_perception_test.py
"""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass, field

import numpy as np
import pytest
from coraplex.demonstrations import RobotDemonstrationRosSession
from coraplex.perception import RoboKudoQuerying
from coraplex.plans.executors import KinematicallySimulatedPlanExecutor
from geometry_msgs.msg import Point, PoseStamped
from geometry_msgs.msg import Pose as PoseMessage
from robokudo_msgs.msg import ObjectDesignator
from semantic_digital_twin.semantic_annotations.mixins import HasRootBody, IsGraspable
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import FixedConnection
from std_msgs.msg import Header
from ultralytics import YOLO

from m1.demonstration import PickAndPlaceDemonstration
from m1.exceptions import SurfaceNotLookedAt
from m1.robot_perception import (
    CameraPerception,
    ChallengeObjectClassNames,
    ShelfLayerContents,
    SurfaceDescription,
    WorldModelPerception,
)
from m1.scene import ChallengeObject, KitchenFurniture, KitchenScene
from perception.robokudo_pipeline.textured_objects import TexturedObject
from perception.robokudo_pipeline.yolo_weights import ModelFile
from perception.shelf_ontology import DetectedObjectCategory
from perception.surfaces import HorizontalRegion, LocatedObject

# %% RoboKudo mocked


@dataclass(kw_only=True)
class FixedAnswerQuerying(RoboKudoQuerying):
    """
    Answers every query with :attr:`answer`, without a running RoboKudo.
    """

    answer: list[ObjectDesignator] = field(default_factory=list)
    """
    The objects every query is answered with.
    """

    def ask(self, *, requested: ObjectDesignator) -> list[ObjectDesignator]:
        """
        :return: :attr:`answer`, whatever is asked for.
        """
        return self.answer


def designator_above_surface(
    *,
    surface: HasRootBody,
    class_name: str,
    height: float,
    leftward_offset: float = 0.0,
) -> ObjectDesignator:
    """
    :param surface: The table or shelf layer the object is seen on.
    :param class_name: The class RoboKudo answers the object with.
    :param height: How far above the top of ``surface`` the object's center is.
    :param leftward_offset: How far along the y axis of the surface's body the object
        stands off the middle of its top.
    :return: The designator RoboKudo answers the object with, its pose in the frame of
        the surface's body.
    """
    box = surface.root.collision.bounding_box_collection_in_frame(
        reference_frame=surface.root
    ).bounding_box()
    return ObjectDesignator(
        type=class_name,
        pose=[
            PoseStamped(
                header=Header(frame_id=surface.root.name.name),
                pose=PoseMessage(
                    position=Point(
                        x=float((box.min_x + box.max_x) / 2),
                        y=float((box.min_y + box.max_y) / 2 + leftward_offset),
                        z=float(box.max_z + height),
                    )
                ),
            )
        ],
    )


def designator_in_robot_frame(
    *,
    perception: CameraPerception,
    surface: HasRootBody,
    class_name: str,
    horizontal_fraction: float,
) -> ObjectDesignator:
    """
    :param perception: The perception whose robot sees the object.
    :param surface: The table or shelf layer the object is seen on.
    :param class_name: The class RoboKudo answers the object with.
    :param horizontal_fraction: Where across the width of ``surface`` the object stands,
        as the robot sees it, from 0 at the left edge to 1 at the right edge.
    :return: The designator RoboKudo answers the object with, its center 6 cm above the
        top of ``surface``, its pose in the frame of the robot's base.
    """
    box = surface.root.collision.bounding_box_collection_in_frame(
        reference_frame=perception.robot_base
    ).bounding_box()
    return ObjectDesignator(
        type=class_name,
        pose=[
            PoseStamped(
                header=Header(frame_id=perception.robot_base.name.name),
                pose=PoseMessage(
                    position=Point(
                        x=float((box.min_x + box.max_x) / 2),
                        y=float(
                            box.max_y - horizontal_fraction * (box.max_y - box.min_y)
                        ),
                        z=float(box.max_z + 0.06),
                    )
                ),
            )
        ],
    )


# %% the kitchen


@dataclass(kw_only=True)
class Kitchen:
    """
    The kitchen of milestone 1 in kinematic simulation, and a perception asking a mocked
    RoboKudo.
    """

    world: World
    """
    The kitchen with the robot and the objects of the challenge.
    """

    perception: CameraPerception
    """
    The perception whose RoboKudo answers with what :attr:`querying` holds.
    """

    querying: FixedAnswerQuerying
    """
    The mocked RoboKudo of :attr:`perception`.
    """

    @property
    def dining_table(self) -> HasRootBody:
        """
        The dining table the Fanta stands on.
        """
        return self.world.get_semantic_annotation_by_name(
            name=KitchenFurniture.DINING_TABLE
        )


@pytest.fixture(scope="module")
def kitchen() -> Iterator[Kitchen]:
    """
    :return: The kitchen of milestone 1, built once for all tests of this module.
    """
    demonstration = PickAndPlaceDemonstration(
        executor_type=KinematicallySimulatedPlanExecutor
    )
    world = demonstration.acquire_world()
    [robot] = world.get_semantic_annotations_by_type(
        semantic_annotation_type=demonstration.used_robot
    )
    querying = FixedAnswerQuerying(ros_node=demonstration.ros_node)
    yield Kitchen(
        world=world,
        perception=CameraPerception(
            world=world, querying=querying, robot_base=robot.root
        ),
        querying=querying,
    )
    demonstration.tear_down()


@pytest.fixture(scope="module")
def kitchen_fixed_to_the_map() -> Iterator[Kitchen]:
    """
    :return: The kitchen of milestone 1 fixed below a map root, as the world the real
        robot's controller serves holds it, built once for all tests of this module.
    """
    demonstration = PickAndPlaceDemonstration(
        executor_type=KinematicallySimulatedPlanExecutor
    )
    demonstration.ros_session = RobotDemonstrationRosSession.start(
        node_name=demonstration.ros_node_name
    )
    world = World.create_with_root_body()
    scene = demonstration.build_scene()
    world.merge_world(
        other=scene,
        root_connection=FixedConnection(parent=world.root, child=scene.root),
    )
    robot = demonstration.robot_specification().spawn(world=world)
    querying = FixedAnswerQuerying(ros_node=demonstration.ros_node)
    yield Kitchen(
        world=world,
        perception=CameraPerception(
            world=world, querying=querying, robot_base=robot.root
        ),
        querying=querying,
    )
    demonstration.tear_down()


@pytest.fixture(params=["kitchen", "kitchen_fixed_to_the_map"])
def any_kitchen(request: pytest.FixtureRequest) -> Kitchen:
    """
    :return: The kitchen of milestone 1, once below the world's root and once fixed
        below a map root.
    """
    return request.getfixturevalue(request.param)


# %% what the robot sees on a surface


def test_challenge_object_seen_on_the_surface_is_seen(any_kitchen: Kitchen) -> None:
    """
    An object of the challenge RoboKudo sees on the surface is among the seen objects.
    """
    any_kitchen.querying.answer = [
        designator_above_surface(
            surface=any_kitchen.dining_table,
            class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
            height=0.06,
        )
    ]
    observation = any_kitchen.perception.see_objects(surface=any_kitchen.dining_table)
    assert observation.seen_objects == [ChallengeObject.FANTA]


def test_robot_says_what_stands_on_the_surface_and_where(kitchen: Kitchen) -> None:
    """
    The sentence names each object on the surface with where it stands.
    """
    kitchen.querying.answer = [
        designator_above_surface(
            surface=kitchen.dining_table,
            class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
            height=0.06,
        )
    ]
    observation = kitchen.perception.see_objects(surface=kitchen.dining_table)
    fanta = LocatedObject(
        class_name=TexturedObject.SODA_FANTA_CAN_ZERO, region=HorizontalRegion.MIDDLE
    )
    assert observation.description == (
        f"On the dining table, I see {fanta.describe()}."
    )


def test_seen_challenge_object_stands_where_it_was_seen(any_kitchen: Kitchen) -> None:
    """
    An object of the challenge RoboKudo sees is moved in the world model to where it was
    seen, its bottom on the top of the surface.
    """
    world = any_kitchen.world
    designator = designator_above_surface(
        surface=any_kitchen.dining_table,
        class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
        height=0.06,
        leftward_offset=0.1,
    )
    any_kitchen.querying.answer = [designator]
    any_kitchen.perception.see_objects(surface=any_kitchen.dining_table)
    seen_position = (
        world.transform(
            spatial_object=RoboKudoQuerying.pose_in(
                world=world, pose_stamped=designator.pose[0]
            ),
            target_frame=world.root,
        )
        .position.to_np()[:2]
        .astype(float)
    )
    fanta = world.get_semantic_annotation_by_name(name=ChallengeObject.FANTA)
    fanta_box, table_box = [
        annotation.root.collision.bounding_box_collection_in_frame(
            reference_frame=world.root
        ).bounding_box()
        for annotation in (fanta, any_kitchen.dining_table)
    ]
    assert np.allclose(
        fanta.root.global_pose.position.to_np()[:2].astype(float), seen_position
    )
    assert fanta_box.min_z == pytest.approx(table_box.max_z, abs=1e-3)


def test_held_object_stays_in_the_hand(any_kitchen: Kitchen) -> None:
    """
    An object the robot holds stays where it is in the hand, and is not among the
    objects seen on the surface, even when RoboKudo sees it there.
    """
    world = any_kitchen.world
    fanta = world.get_semantic_annotation_by_name(name=ChallengeObject.FANTA)
    kitchen_parent = fanta.root.parent_connection.parent
    world_T_fanta = fanta.root.global_pose.to_np()
    with world.modify_world():
        world.move_branch(
            branch_root=fanta.root, new_parent=any_kitchen.perception.robot_base
        )
    any_kitchen.querying.answer = [
        designator_above_surface(
            surface=any_kitchen.dining_table,
            class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
            height=0.06,
            leftward_offset=-0.2,
        )
    ]
    observation = any_kitchen.perception.see_objects(surface=any_kitchen.dining_table)
    held_pose = fanta.root.global_pose.to_np()
    with world.modify_world():
        world.move_branch(branch_root=fanta.root, new_parent=kitchen_parent)
    assert observation.seen_objects == []
    assert np.allclose(held_pose, world_T_fanta)


def test_object_above_the_surface_is_not_on_it(kitchen: Kitchen) -> None:
    """
    An object RoboKudo sees high above the surface, such as on the next shelf layer,
    does not stand on the surface.
    """
    kitchen.querying.answer = [
        designator_above_surface(
            surface=kitchen.dining_table,
            class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
            height=1.0,
        )
    ]
    observation = kitchen.perception.see_objects(surface=kitchen.dining_table)
    assert observation.seen_objects == []
    assert observation.description == SurfaceDescription.SEEING_NOTHING.format(
        surface=kitchen.perception.find_spoken_name(surface=kitchen.dining_table)
    )


def test_other_object_is_said_but_not_seen(kitchen: Kitchen) -> None:
    """
    An object that is not one of the challenge is said, but is not among the seen
    objects.
    """
    kitchen.querying.answer = [
        designator_above_surface(
            surface=kitchen.dining_table, class_name="apple", height=0.04
        )
    ]
    observation = kitchen.perception.see_objects(surface=kitchen.dining_table)
    apple = LocatedObject(class_name="apple", region=HorizontalRegion.MIDDLE)
    assert observation.seen_objects == []
    assert observation.description == (
        f"On the dining table, I see {apple.describe()}."
    )


def test_objects_are_said_from_left_to_right(kitchen: Kitchen) -> None:
    """
    The sentence names the objects from left to right, as the robot sees them, each with
    the third of the surface it stands in.
    """
    kitchen.querying.answer = [
        designator_in_robot_frame(
            perception=kitchen.perception,
            surface=kitchen.dining_table,
            class_name="apple",
            horizontal_fraction=0.85,
        ),
        designator_in_robot_frame(
            perception=kitchen.perception,
            surface=kitchen.dining_table,
            class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
            horizontal_fraction=0.15,
        ),
    ]
    observation = kitchen.perception.see_objects(surface=kitchen.dining_table)
    assert observation.description == SurfaceDescription.SEEING_OBJECTS.format(
        surface=kitchen.perception.find_spoken_name(surface=kitchen.dining_table),
        objects=LocatedObject.join_descriptions(
            located_objects=[
                LocatedObject(
                    class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
                    region=HorizontalRegion.LEFT,
                ),
                LocatedObject(class_name="apple", region=HorizontalRegion.RIGHT),
            ]
        ),
    )


def test_object_slightly_below_the_top_is_on_it(kitchen: Kitchen) -> None:
    """
    An object whose center RoboKudo sees less than
    :attr:`~m1.robot_perception.CameraPerception.center_depth_below_top` below the top
    of the surface stands on it.
    """
    kitchen.querying.answer = [
        designator_above_surface(
            surface=kitchen.dining_table,
            class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
            height=-kitchen.perception.center_depth_below_top / 2,
        )
    ]
    observation = kitchen.perception.see_objects(surface=kitchen.dining_table)
    assert observation.seen_objects == [ChallengeObject.FANTA]


def test_object_too_far_below_the_top_is_not_on_it(kitchen: Kitchen) -> None:
    """
    An object whose center RoboKudo sees further below the top of the surface than
    :attr:`~m1.robot_perception.CameraPerception.center_depth_below_top` does not stand
    on it.
    """
    kitchen.querying.answer = [
        designator_above_surface(
            surface=kitchen.dining_table,
            class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
            height=-2 * kitchen.perception.center_depth_below_top,
        )
    ]
    observation = kitchen.perception.see_objects(surface=kitchen.dining_table)
    assert observation.seen_objects == []


def test_shelf_neighbours_of_a_surface_never_looked_at_are_refused(
    kitchen: Kitchen,
) -> None:
    """
    The objects on a shelf layer the perception never looked at are not known.
    """
    [layer, *_] = KitchenScene.find_shelf_layers(world=kitchen.world)
    perception = CameraPerception(
        world=kitchen.world,
        querying=kitchen.querying,
        robot_base=kitchen.perception.robot_base,
    )
    with pytest.raises(SurfaceNotLookedAt):
        perception.find_shelf_neighbours(
            contents=ShelfLayerContents(layer=layer, seen_objects=[])
        )


@pytest.mark.parametrize("challenge_object", list(ChallengeObject))
def test_every_challenge_object_has_a_detected_class(
    challenge_object: ChallengeObject,
) -> None:
    """
    Each object of the challenge is detected as at least one class of the YOLO model.
    """
    assert any(
        member.value.challenge_object is challenge_object
        for member in ChallengeObjectClassNames
    )


# %% the stand-in perception


def test_world_model_sees_the_objects_standing_on_the_surface(kitchen: Kitchen) -> None:
    """
    The stand-in perception sees the objects the challenge sets on the small table.
    """
    coffee_table = kitchen.world.get_semantic_annotation_by_name(
        name=KitchenFurniture.COFFEE_TABLE
    )
    observation = WorldModelPerception(world=kitchen.world).see_objects(
        surface=coffee_table
    )
    assert set(observation.seen_objects) == {
        placement.body_name
        for placement in KitchenScene.create_challenge_setup().table_objects[
            KitchenFurniture.COFFEE_TABLE
        ]
    }


def test_world_model_says_nothing_stands_on_an_empty_shelf_layer(
    kitchen: Kitchen,
) -> None:
    """
    On a shelf layer nothing stands on, the stand-in perception sees nothing and says
    so.
    """
    perception = WorldModelPerception(world=kitchen.world)
    top_layer = KitchenScene.find_shelf_layers(world=kitchen.world)[-1]
    observation = perception.see_objects(surface=top_layer)
    assert observation.seen_objects == []
    assert observation.description == SurfaceDescription.SEEING_NOTHING.format(
        surface=perception.find_spoken_name(surface=top_layer)
    )


# %% the YOLO weights


@pytest.mark.parametrize("model_file", list(ModelFile))
def test_every_detected_class_has_a_category(model_file: ModelFile) -> None:
    """
    Every class the YOLO weights detect has a class in the ontology, so the robot can
    choose a shelf layer for it.
    """
    uncategorized = [
        class_name
        for class_name in YOLO(str(model_file)).names.values()
        if DetectedObjectCategory.categorize(class_name=class_name) is IsGraspable
    ]
    assert uncategorized == []


@pytest.mark.parametrize("model_file", list(ModelFile))
def test_weights_detect_every_challenge_object(model_file: ModelFile) -> None:
    """
    The YOLO weights detect every class an object of the challenge is detected as.
    """
    class_names = set(YOLO(str(model_file)).names.values())
    assert {
        class_name
        for member in ChallengeObjectClassNames
        for class_name in member.value.class_names
    } <= class_names


# %% the choice of the shelf layer


def test_object_goes_onto_the_shelf_layer_with_its_category(kitchen: Kitchen) -> None:
    """
    The Fanta goes onto the shelf layer the robot saw a cola on, both drinks.
    """
    layers_from_top = list(
        reversed(KitchenScene.find_shelf_layers(world=kitchen.world))
    )
    layer_contents = []
    for shelf_number, layer in enumerate(layers_from_top, start=1):
        kitchen.querying.answer = (
            [
                designator_above_surface(
                    surface=layer, class_name="soda_cocacocla_can_zero", height=0.06
                )
            ]
            if shelf_number == 2
            else []
        )
        observation = kitchen.perception.see_objects(surface=layer)
        layer_contents.append(
            ShelfLayerContents(layer=layer, seen_objects=observation.seen_objects)
        )
    choice = kitchen.perception.choose_shelf_layer(
        stored_object=ChallengeObject.FANTA, layer_contents=layer_contents
    )
    assert choice.layer is layers_from_top[1]
    assert choice.description == (
        "I will put the fanta on shelf 2, next to the soda cocacocla can zero, "
        "because both are drinks."
    )


def test_world_model_puts_object_next_to_its_category(kitchen: Kitchen) -> None:
    """
    The stand-in perception puts the Fanta next to the cola, both drinks, even on the
    bottom shelf layer.
    """
    layers_from_top = list(
        reversed(KitchenScene.find_shelf_layers(world=kitchen.world))
    )
    layer_contents = [
        ShelfLayerContents(
            layer=layer,
            seen_objects=[ChallengeObject.COLA] if layer is layers_from_top[-1] else [],
        )
        for layer in layers_from_top
    ]
    choice = WorldModelPerception(world=kitchen.world).choose_shelf_layer(
        stored_object=ChallengeObject.FANTA, layer_contents=layer_contents
    )
    assert choice.layer is layers_from_top[-1]
    assert choice.description == (
        f"I will put the fanta on shelf {len(layers_from_top)}, next to the cola, "
        "because both are drinks."
    )
