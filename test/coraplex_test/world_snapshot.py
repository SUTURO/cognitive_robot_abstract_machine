from __future__ import annotations

from dataclasses import dataclass
from uuid import UUID

import numpy as np
from typing_extensions import Self

from semantic_digital_twin.collision_checking.collision_matrix import CollisionRule
from semantic_digital_twin.world import World


@dataclass(kw_only=True)
class WorldSnapshot:
    """
    The model version, degree of freedom states and temporary collision rules of a world
    at one point in time, to which the world can be returned.
    """

    world: World
    """
    The world whose state is captured.
    """

    model_version: int
    """
    The model version of :attr:`world` when the snapshot was captured.
    """

    degree_of_freedom_states: dict[UUID, np.ndarray]
    """
    The position, velocity, acceleration and jerk of every degree of freedom of
    :attr:`world` when the snapshot was captured.
    """

    temporary_collision_rules: list[CollisionRule]
    """
    The temporary collision rules in force in :attr:`world` when the snapshot was
    captured, such as an allowance that outlives the action that put it in force.
    """

    @classmethod
    def capture(cls, *, world: World) -> Self:
        """
        :param world: The world to capture.
        :return: A snapshot of the current model version and state of ``world``.
        """
        return cls(
            world=world,
            model_version=world.get_world_model_manager().version,
            degree_of_freedom_states=dict(world.state.items()),
            temporary_collision_rules=list(world.collision_manager.temporary_rules),
        )

    def restore(self) -> None:
        """
        Roll back every model modification made since the snapshot was captured, then
        restore the captured degree of freedom states and temporary collision rules.
        """
        self.world.rollback_to_version(version=self.model_version)
        for degree_of_freedom_id, values in self.degree_of_freedom_states.items():
            self.world.state[degree_of_freedom_id] = values
        self.world.notify_state_change()
        collision_manager = self.world.collision_manager
        collision_manager.clear_temporary_rules()
        collision_manager.extend_temporary_rule(rules=self.temporary_collision_rules)
        collision_manager.update_collision_matrix()
