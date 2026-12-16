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
from semantic_digital_twin.semantic_annotations.mixins import HasRootBody
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import FixedConnection
from std_msgs.msg import Header

from m1.demonstration import PickAndPlaceDemonstration
from m1.robot_perception import (
    CameraPerception,
    ChallengeObjectClassNames,
    ShelfLayerContents,
    WorldModelPerception,
)
from m1.scene import ChallengeObject, KitchenFurniture, KitchenScene
from perception.surfaces import HorizontalRegion, LocatedObject
from perception.robokudo_pipeline.textured_objects import TexturedObject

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

    def ask(self, requested: ObjectDesignator) -> list[ObjectDesignator]:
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
    box = surface.root.collision.as_bounding_box_collection_in_frame(
        surface.root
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
        return self.world.get_semantic_annotation_by_name(KitchenFurniture.DINING_TABLE)


@pytest.fixture(scope="module")
def kitchen() -> Iterator[Kitchen]:
    """
    :return: The kitchen of milestone 1, built once for all tests of this module.
    """
    demonstration = PickAndPlaceDemonstration(
        executor_type=KinematicallySimulatedPlanExecutor, is_silent=True
    )
    world = demonstration.acquire_world()
    [robot] = world.get_semantic_annotations_by_type(demonstration.used_robot)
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
        demonstration.ros_node_name
    )
    world = World.create_with_root_body()
    scene = demonstration.build_scene()
    world.merge_world(
        scene, root_connection=FixedConnection(parent=world.root, child=scene.root)
    )
    robot = demonstration.robot_specification().spawn(world)
    querying = FixedAnswerQuerying(ros_node=demonstration.ros_node)
    yield Kitchen(
        world=world,
        perception=CameraPerception(
            world=world, querying=querying, robot_base=robot.root
        ),
        querying=querying,
    )
    demonstration.tear_down()


# %% what the robot sees on a surface


def test_challenge_object_seen_on_the_surface_is_seen(kitchen: Kitchen) -> None:
    """
    An object of the challenge RoboKudo sees on the surface is among the seen objects.
    """
    kitchen.querying.answer = [
        designator_above_surface(
            surface=kitchen.dining_table,
            class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
            height=0.06,
        )
    ]
    observation = kitchen.perception.see_objects(surface=kitchen.dining_table)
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


def test_seen_challenge_object_stands_where_it_was_seen(kitchen: Kitchen) -> None:
    """
    An object of the challenge RoboKudo sees is moved in the world model to where it was
    seen, its bottom on the top of the surface.
    """
    designator = designator_above_surface(
        surface=kitchen.dining_table,
        class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
        height=0.06,
        leftward_offset=0.1,
    )
    kitchen.querying.answer = [designator]
    kitchen.perception.see_objects(surface=kitchen.dining_table)
    seen_position = (
        kitchen.world.transform(
            RoboKudoQuerying.pose_in(kitchen.world, designator.pose[0]),
            kitchen.world.root,
        )
        .position.to_np()[:2]
        .astype(float)
    )
    fanta = kitchen.world.get_semantic_annotation_by_name(ChallengeObject.FANTA)
    fanta_box, table_box = [
        annotation.root.collision.as_bounding_box_collection_in_frame(
            kitchen.world.root
        ).bounding_box()
        for annotation in (fanta, kitchen.dining_table)
    ]
    assert np.allclose(
        fanta.root.global_pose.position.to_np()[:2].astype(float), seen_position
    )
    assert fanta_box.min_z == pytest.approx(table_box.max_z, abs=1e-3)


def test_held_object_stays_in_the_hand(kitchen: Kitchen) -> None:
    """
    An object the robot holds stays where it is in the hand, and is not among the
    objects seen on the surface, even when RoboKudo sees it there.
    """
    fanta = kitchen.world.get_semantic_annotation_by_name(ChallengeObject.FANTA)
    world_T_fanta = fanta.root.global_pose.to_np()
    with kitchen.world.modify_world():
        kitchen.world.move_branch(
            branch_root=fanta.root, new_parent=kitchen.perception.robot_base
        )
    kitchen.querying.answer = [
        designator_above_surface(
            surface=kitchen.dining_table,
            class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
            height=0.06,
            leftward_offset=-0.2,
        )
    ]
    observation = kitchen.perception.see_objects(surface=kitchen.dining_table)
    held_pose = fanta.root.global_pose.to_np()
    with kitchen.world.modify_world():
        kitchen.world.move_branch(branch_root=fanta.root, new_parent=kitchen.world.root)
    assert observation.seen_objects == []
    assert np.allclose(held_pose, world_T_fanta)


def test_object_in_the_kitchen_fixed_to_the_map_is_seen(
    kitchen_fixed_to_the_map: Kitchen,
) -> None:
    """
    An object of the challenge RoboKudo sees on the surface is among the seen objects,
    though it hangs below the kitchen rather than the world's root.
    """
    kitchen_fixed_to_the_map.querying.answer = [
        designator_above_surface(
            surface=kitchen_fixed_to_the_map.dining_table,
            class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
            height=0.06,
        )
    ]
    observation = kitchen_fixed_to_the_map.perception.see_objects(
        surface=kitchen_fixed_to_the_map.dining_table
    )
    assert observation.seen_objects == [ChallengeObject.FANTA]


def test_object_in_the_kitchen_fixed_to_the_map_stands_where_it_was_seen(
    kitchen_fixed_to_the_map: Kitchen,
) -> None:
    """
    An object of the challenge hanging below the kitchen is moved in the world model to
    where RoboKudo saw it.
    """
    designator = designator_above_surface(
        surface=kitchen_fixed_to_the_map.dining_table,
        class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
        height=0.06,
        leftward_offset=0.1,
    )
    kitchen_fixed_to_the_map.querying.answer = [designator]
    kitchen_fixed_to_the_map.perception.see_objects(
        surface=kitchen_fixed_to_the_map.dining_table
    )
    world = kitchen_fixed_to_the_map.world
    seen_position = (
        world.transform(RoboKudoQuerying.pose_in(world, designator.pose[0]), world.root)
        .position.to_np()[:2]
        .astype(float)
    )
    fanta = world.get_semantic_annotation_by_name(ChallengeObject.FANTA)
    assert np.allclose(
        fanta.root.global_pose.position.to_np()[:2].astype(float), seen_position
    )


def test_held_object_in_the_kitchen_fixed_to_the_map_stays_in_the_hand(
    kitchen_fixed_to_the_map: Kitchen,
) -> None:
    """
    An object the robot holds stays where it is in the hand, and is not among the
    objects seen on the surface, even when RoboKudo sees it there.
    """
    world = kitchen_fixed_to_the_map.world
    fanta = world.get_semantic_annotation_by_name(ChallengeObject.FANTA)
    kitchen_parent = fanta.root.parent_connection.parent
    world_T_fanta = fanta.root.global_pose.to_np()
    with world.modify_world():
        world.move_branch(
            branch_root=fanta.root,
            new_parent=kitchen_fixed_to_the_map.perception.robot_base,
        )
    kitchen_fixed_to_the_map.querying.answer = [
        designator_above_surface(
            surface=kitchen_fixed_to_the_map.dining_table,
            class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
            height=0.06,
            leftward_offset=-0.2,
        )
    ]
    observation = kitchen_fixed_to_the_map.perception.see_objects(
        surface=kitchen_fixed_to_the_map.dining_table
    )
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
    assert observation.description == "On the dining table, I see nothing."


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
