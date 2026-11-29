"""
Collision rules about the objects a gripper holds by friction.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from semantic_digital_twin.collision_checking.collision_matrix import CollisionCheck
from semantic_digital_twin.collision_checking.collision_rules import AllowCollisionRule
from semantic_digital_twin.reasoning.robot_predicates import bodies_in_gripper
from semantic_digital_twin.robots.robot_part_mixins import HasTwoFingers
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.world_entity import Body

# %% gripped objects


@dataclass(kw_only=True)
class AllowCollisionWithGrippedObjects(AllowCollisionRule):
    """
    Allows collisions between a robot and the graspable objects between its fingers,
    whichever they are, also where only friction holds them.

    .. note:: The collision matrix follows an object being gripped or released only once
        it is updated, as it is when an action with collision rules starts or ends.
    """

    robot: AbstractRobot
    """
    The robot that may touch what it grips.
    """

    _last_world_state_version: int = field(init=False, default=-1, compare=False)
    """
    The version of the world state the gripped objects were last looked for in.
    """

    def is_up_to_date(self, world: World) -> bool:
        """
        Differs from :meth:`CollisionRule.is_up_to_date` in also being outdated once the
        world state changed, since gripping by friction leaves the world model as it is.
        """
        # Which bodies are in a gripper is sampled, so it may differ between two looks
        # at one state, while the collision manager compares matrices of one state.
        return (
            super().is_up_to_date(world)
            and self._last_world_state_version == world.state.version
        )

    def _update(self, world: World) -> None:
        self.allowed_collision_pairs = {
            CollisionCheck.create_and_validate(robot_body, gripped_body)
            for gripped_body in self._gripped_objects(world=world)
            for robot_body in self.robot.bodies_with_collision
        }
        self._last_world_state_version = world.state.version

    def _gripped_objects(self, *, world: World) -> set[Body]:
        """
        :param world: The world of :attr:`robot`.
        :return: The bodies of the graspable objects between the fingers of
            :attr:`robot`, without those that are part of it.
        """
        bodies_between_fingers = {
            body
            for gripper in self.robot.all_end_effectors
            if isinstance(gripper, HasTwoFingers)
            for body in bodies_in_gripper(gripper)
        }
        graspable_bodies = {
            graspable.root
            for graspable in world.get_semantic_annotations_by_type(IsGraspable)
        }
        return (bodies_between_fingers & graspable_bodies) - set(
            self.robot.bodies_with_collision
        )
