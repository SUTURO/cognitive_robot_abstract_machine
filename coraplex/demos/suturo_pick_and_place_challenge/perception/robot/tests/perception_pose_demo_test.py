"""
Tests of the perception pose demo: it runs in kinematic simulation with RoboKudo mocked,
and the YOLO weights and the meshes of its RoboKudo pipeline are checked where they are
present.

Run it from the ``robot`` folder, with ROS 2 and the ROS workspace sourced::

    python -m pytest tests/perception_pose_demo_test.py
"""

from __future__ import annotations

from dataclasses import dataclass

import pytest
from ament_index_python.packages import get_packages_with_prefixes
from coraplex.perception import RoboKudoQuerying
from coraplex.plans.executors import KinematicallySimulatedPlanExecutor
from geometry_msgs.msg import Point, PoseStamped
from geometry_msgs.msg import Pose as PoseMessage
from krrood_spatial_math.spatial_types import Pose
from robokudo_msgs.msg import ObjectDesignator
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.world import World
from std_msgs.msg import Header
from ultralytics import YOLO

import perception_pose_demo as demo
from perception_m1_robokudo.descriptors.analysis_engines.say_what_is_seen import (
    ModelFile,
)
from perception_m1_robokudo.textured_objects import TexturedObject

# %% running the demo


@dataclass(kw_only=True)
class SimulatedRun:
    """
    One run of the demo in kinematic simulation, RoboKudo answering that it sees
    nothing.
    """

    demonstration: demo.PoseWhatIsSeenDemonstration
    """
    The demonstration that ran.
    """

    world: World
    """
    The world the demonstration ran in.
    """


@pytest.fixture(scope="module")
def simulated_run() -> SimulatedRun:
    """
    :return: The demo run once in kinematic simulation.
    """
    demonstration = demo.PoseWhatIsSeenDemonstration(
        executor_type=KinematicallySimulatedPlanExecutor
    )
    with pytest.MonkeyPatch.context() as monkeypatch:
        monkeypatch.setattr(RoboKudoQuerying, "ask", lambda querying, requested: [])
        world = demonstration.run()
    return SimulatedRun(demonstration=demonstration, world=world)


@pytest.fixture(scope="module")
def object_in_front_of_camera(simulated_run: SimulatedRun) -> Pose:
    """
    :return: A pose half a meter in front of the HSR's head camera.
    """
    [hsrb] = simulated_run.world.get_semantic_annotations_by_type(HSRB)
    return Pose.from_xyz_rpy(z=0.5, reference_frame=hsrb.get_default_camera().root)


def posed_designator(*, object_type: str, pose: Pose) -> ObjectDesignator:
    """
    :param object_type: The class RoboKudo answers the object with.
    :param pose: Where RoboKudo answers the object stands.
    :return: The designator RoboKudo answers the object with.
    """
    return ObjectDesignator(
        type=object_type,
        pose=[
            PoseStamped(
                header=Header(frame_id=pose.reference_frame.name.name),
                pose=PoseMessage(position=Point(x=pose.x, y=pose.y, z=pose.z)),
            )
        ],
    )


# %% describing what is seen


def test_posed_object_is_described_at_its_world_position(
    simulated_run: SimulatedRun, object_in_front_of_camera: Pose
) -> None:
    world = simulated_run.world
    position = (
        world.transform(object_in_front_of_camera, world.root)
        .position.to_np()[:3]
        .round(3)
        .tolist()
    )
    description = simulated_run.demonstration.describe_seen_objects(
        world=world,
        seen_objects=[
            posed_designator(
                object_type=TexturedObject.SODA_FANTA_CAN_ZERO,
                pose=object_in_front_of_camera,
            )
        ],
    )
    assert description == (
        f"RoboKudo poses: ['{TexturedObject.SODA_FANTA_CAN_ZERO} at {position}']"
    )


def test_object_without_pose_is_left_out(simulated_run: SimulatedRun) -> None:
    description = simulated_run.demonstration.describe_seen_objects(
        world=simulated_run.world, seen_objects=[ObjectDesignator(type="cup_small")]
    )
    assert description == "RoboKudo poses: []"


# %% the weights and meshes of the RoboKudo pipeline


@pytest.mark.skipif(
    not ModelFile.ULTIMATE_MODEL_V8.exists(),
    reason="The YOLO weights are git-ignored and copied into the models folder by hand",
)
def test_weights_detect_every_textured_object() -> None:
    class_names = set(YOLO(str(ModelFile.ULTIMATE_MODEL_V8)).names.values())
    assert set(TexturedObject) <= class_names


@pytest.mark.skipif(
    "iai_objects" not in get_packages_with_prefixes(),
    reason="The ROS package iai_objects is installed only on the robot's laptop",
)
@pytest.mark.parametrize("textured_object", list(TexturedObject))
def test_textured_object_has_a_mesh(textured_object: TexturedObject) -> None:
    assert textured_object.mesh_file.is_file()
