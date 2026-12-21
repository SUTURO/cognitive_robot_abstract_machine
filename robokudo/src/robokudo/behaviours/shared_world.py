"""
Sharing RoboKudo's world with the other processes that act on the semantic digital twin.
"""

from __future__ import annotations

# %% Imports
from datetime import timedelta

from py_trees.behaviour import Behaviour
from py_trees.common import Status
from semantic_digital_twin.adapters.ros.node_registry import ROSNodeRegistry
from semantic_digital_twin.adapters.ros.world_fetcher import join_shared_world
from typing_extensions import Any

import robokudo.world

# %% behaviour


class JoinSharedWorld(Behaviour):
    """
    Makes RoboKudo's world the world another process serves, kept in step with it in
    both directions, so that the pipeline sees the robot as the other processes do,
    such as the hand a grasp has to fit.

    .. note::
       The world is joined when the tree is set up, before the camera registers itself
       in RoboKudo's world.
    """

    def __init__(
        self,
        *,
        fetch_timeout: timedelta = timedelta(seconds=60),
        name: str = "JoinSharedWorld",
    ) -> None:
        """
        :param fetch_timeout: How long to wait for a process to serve its world.
        :param name: The name of the node in the tree.
        """
        super().__init__(name=name)
        self.fetch_timeout = fetch_timeout
        """
        How long to wait for a process to serve its world.
        """

    def setup(self, **kwargs: Any) -> None:
        """
        Join the served world and make it RoboKudo's world.

        :raises TimeoutError: If no process serves its world within
            :attr:`fetch_timeout`.
        """
        world = join_shared_world(
            node=ROSNodeRegistry().get(),
            timeout_seconds=self.fetch_timeout.total_seconds(),
        )
        robokudo.world.set_world(world)
        robokudo.world.init_world_entity_tracker_from_world(world)

    def update(self) -> Status:
        """
        :return: SUCCESS, the world being shared since the tree was set up.
        """
        return Status.SUCCESS
