"""
Tests of the collision rules about the objects a gripper holds by friction.
"""

from __future__ import annotations

from dataclasses import dataclass

import pytest

from krrood.adapters.json_serializer import from_json, to_json
from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix
from semantic_digital_twin.adapters.world_entity_kwargs_tracker import (
    WorldEntityWithIDKwargsTracker,
)
from semantic_digital_twin.collision_checking import gripped_object_rules
from semantic_digital_twin.collision_checking.collision_matrix import CollisionCheck
from semantic_digital_twin.collision_checking.gripped_object_rules import (
    AllowCollisionWithGrippedObjects,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.robots.pr2 import PR2
from semantic_digital_twin.semantic_annotations.semantic_annotations import Bowl
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import Connection6DoF
from semantic_digital_twin.world_description.geometry import Box, Scale
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from semantic_digital_twin.world_description.world_entity import Body

# %% fixtures


@dataclass(kw_only=True)
class LooseBodyBesideRobot:
    """
    A body connected to the world root only, which a gripper can hold by friction.
    """

    world: World
    """
    The world of the robot and the body.
    """

    robot: PR2
    """
    The robot that can grip the body.
    """

    body: Body
    """
    The body to grip.
    """

    def move_between_fingers(self) -> None:
        """
        Put the body between the fingers of the left gripper, off its centre, leaving
        the world model unchanged.
        """
        tool_frame = self.robot.left_arm.end_effector.tool_frame
        self._move_to(
            world_T_body=tool_frame.global_transform
            @ HomogeneousTransformationMatrix.from_xyz_rpy(
                z=0.1, reference_frame=tool_frame
            )
        )

    def move_away(self) -> None:
        """
        Put the body out of reach of the robot, leaving the world model unchanged.
        """
        self._move_to(
            world_T_body=HomogeneousTransformationMatrix.from_xyz_rpy(
                x=10.0, reference_frame=self.world.root
            )
        )

    def _move_to(self, *, world_T_body: HomogeneousTransformationMatrix) -> None:
        """
        :param world_T_body: Where to put the body.
        """
        self.body.parent_connection.origin = world_T_body
        self.world.notify_state_change()


@pytest.fixture
def loose_body(pr2_world_copy: World) -> LooseBodyBesideRobot:
    """
    A loose body out of reach of the PR2, which is not annotated as graspable.
    """
    [robot] = pr2_world_copy.get_semantic_annotations_by_type(PR2)
    body = Body(
        name=PrefixedName("loose"),
        collision=ShapeCollection([Box(scale=Scale(0.05, 0.05, 0.3))]),
    )
    with pr2_world_copy.modify_world():
        pr2_world_copy.add_connection(
            Connection6DoF.create_with_dofs(
                world=pr2_world_copy, parent=pr2_world_copy.root, child=body
            )
        )
    loose_body = LooseBodyBesideRobot(world=pr2_world_copy, robot=robot, body=body)
    loose_body.move_away()
    return loose_body


@pytest.fixture
def loose_object(loose_body: LooseBodyBesideRobot) -> LooseBodyBesideRobot:
    """
    A loose body out of reach of the PR2 that is annotated as a graspable object.
    """
    with loose_body.world.modify_world():
        loose_body.world.add_semantic_annotation(Bowl(root=loose_body.body))
    return loose_body


# %% objects held by friction


def test_an_object_out_of_the_gripper_stays_checked(
    loose_object: LooseBodyBesideRobot,
) -> None:
    """
    The robot keeps clear of an object it does not grip.
    """
    rule = AllowCollisionWithGrippedObjects(robot=loose_object.robot)
    rule.update(loose_object.world)
    assert rule.allowed_collision_pairs == set()


def test_the_rule_follows_gripping_and_releasing_an_object(
    loose_object: LooseBodyBesideRobot,
) -> None:
    """
    The robot may touch an object while it is between the fingers, even off their
    centre, although neither gripping nor releasing it changes the world model.
    """
    rule = AllowCollisionWithGrippedObjects(robot=loose_object.robot)
    rule.update(loose_object.world)

    loose_object.move_between_fingers()
    rule.update(loose_object.world)
    assert rule.allowed_collision_pairs == {
        CollisionCheck.create_and_validate(robot_body, loose_object.body)
        for robot_body in loose_object.robot.bodies_with_collision
    }

    loose_object.move_away()
    rule.update(loose_object.world)
    assert rule.allowed_collision_pairs == set()


def test_a_gripped_body_that_is_no_graspable_object_stays_checked(
    loose_body: LooseBodyBesideRobot,
) -> None:
    """
    The robot keeps clear of furniture between its fingers, such as the edge of a table.
    """
    loose_body.move_between_fingers()
    rule = AllowCollisionWithGrippedObjects(robot=loose_body.robot)
    rule.update(loose_body.world)
    assert rule.allowed_collision_pairs == set()


def test_the_rule_is_the_same_whenever_updated_in_one_world_state(
    loose_object: LooseBodyBesideRobot, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    Which bodies are in a gripper is sampled, so the rule samples a world state once.
    """
    rule = AllowCollisionWithGrippedObjects(robot=loose_object.robot)
    loose_object.move_between_fingers()
    rule.update(loose_object.world)
    allowed_pairs = set(rule.allowed_collision_pairs)

    monkeypatch.setattr(gripped_object_rules, "bodies_in_gripper", lambda gripper: [])
    rule.update(loose_object.world)

    assert rule.allowed_collision_pairs == allowed_pairs


def test_a_rule_read_from_json_looks_into_the_gripper_itself(
    loose_object: LooseBodyBesideRobot,
) -> None:
    """
    A receiver of an updated rule finds the gripped objects anew, even in the world
    state the rule was sent in.
    """
    loose_object.move_between_fingers()
    rule = AllowCollisionWithGrippedObjects(robot=loose_object.robot)
    rule.update(loose_object.world)
    tracker = WorldEntityWithIDKwargsTracker.from_world(loose_object.world)

    received_rule = from_json(to_json(rule), **tracker.create_kwargs())
    received_rule.update(loose_object.world)

    assert received_rule == rule
    assert received_rule.allowed_collision_pairs == rule.allowed_collision_pairs
