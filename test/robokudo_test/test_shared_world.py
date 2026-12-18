"""
Tests for making RoboKudo's world the world another process serves, kept in step with
it.
"""

from __future__ import annotations

# %% Imports
import threading
from collections.abc import Iterator

import pytest
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from semantic_digital_twin.adapters.ros.node_registry import ROSNodeRegistry
from semantic_digital_twin.adapters.ros.world_fetcher import FetchWorldServer
from semantic_digital_twin.adapters.ros.world_synchronizer import WorldSynchronizer
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import FixedConnection
from semantic_digital_twin.world_description.world_entity import Body

import robokudo.world
from robokudo.behaviours.shared_world import JoinSharedWorld

from ..semantic_digital_twin_test.test_ros.test_world_synchronizer import (
    wait_for_condition,
)

# %% Fixtures


@pytest.fixture
def spinning_node() -> Iterator[Node]:
    """
    :return: RoboKudo's ROS node, spun in the background as RoboKudo spins it.
    """
    node = Node("shared_world_test")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    ROSNodeRegistry().register(node)
    yield node
    ROSNodeRegistry().clear(node)
    executor.shutdown()
    spin_thread.join()
    node.destroy_node()


@pytest.fixture
def served_world(spinning_node: Node) -> Iterator[World]:
    """
    :return: A world of a map and a robot standing in it, served and published by
        another process.
    """
    world = World.create_with_root_body("map")
    add_body_fixed_to_root(world=world, name="robot")
    synchronizer = WorldSynchronizer(node=spinning_node, _world=world)
    server = FetchWorldServer(node=spinning_node, world=world)
    yield world
    server.close()
    synchronizer.close()


def add_body_fixed_to_root(*, world: World, name: str) -> None:
    """
    Add a body called ``name`` to ``world``, fixed to its root.
    """
    with world.modify_world():
        body = Body(name=PrefixedName(name))
        world.add_body(body)
        world.add_connection(FixedConnection(parent=world.root, child=body))


def body_names(world: World) -> set[str]:
    """
    :return: The names of the bodies of ``world``.
    """
    return {body.name.name for body in world.bodies}


# %% joining


def test_robokudo_takes_the_served_world_as_its_own(served_world: World) -> None:
    """
    Once the tree is set up, RoboKudo's world holds what the served world holds.
    """
    JoinSharedWorld().setup()

    joined_world = robokudo.world.world_instance()
    assert joined_world is not served_world
    assert body_names(joined_world) == body_names(served_world)
    WorldSynchronizer.of_world(joined_world).close()


def test_an_object_robokudo_records_reaches_the_served_world(
    served_world: World,
) -> None:
    """
    A body added to RoboKudo's world is added to the served world too.
    """
    JoinSharedWorld().setup()
    joined_world = robokudo.world.world_instance()

    add_body_fixed_to_root(world=joined_world, name="laundry_basket")

    assert wait_for_condition(lambda: "laundry_basket" in body_names(served_world))
    WorldSynchronizer.of_world(joined_world).close()
