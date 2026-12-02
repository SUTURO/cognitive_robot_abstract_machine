"""
Tests of the perception M1 demo: it runs in kinematic simulation with RoboKudo mocked,
and the YOLO weights of its RoboKudo pipeline are checked where they are present.

Run it from the ``robot`` folder, with ROS 2 and the ROS workspace sourced::

    python -m pytest tests/perception_m1_demo_test.py
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import pytest
from coraplex.perception import RoboKudoQuerying
from coraplex.plans.executors import KinematicallySimulatedPlanExecutor
from krrood_spatial_math.spatial_types import Pose
from robokudo_msgs.msg import ObjectDesignator
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.world import World
from ultralytics import YOLO

import perception_m1_demo as demo
from perception_m1_robokudo.descriptors.analysis_engines.say_what_is_seen import (
    AnalysisEngine,
    ModelFile,
)

# %% mocking RoboKudo


@dataclass(kw_only=True)
class QueryRecorder:
    """Records every query it is asked and answers each with
    :attr:`seen_objects`."""

    seen_objects: list[ObjectDesignator]
    """
    The object designators every query is answered with.
    """

    requests: list[ObjectDesignator] = field(default_factory=list)
    """
    The object designators asked for, in the order they were asked.
    """

    def answer(self, *, requested: ObjectDesignator) -> list[ObjectDesignator]:
        """
        :param requested: What the pipeline is asked for.
        :return: :attr:`seen_objects`.
        """
        self.requests.append(requested)
        return self.seen_objects


@dataclass(kw_only=True)
class SimulatedRun:
    """
    One run of the demo in kinematic simulation, with RoboKudo mocked.
    """

    demonstration: demo.SayWhatIsSeenDemonstration
    """
    The demonstration that ran.
    """

    world: World
    """
    The world the demonstration ran in.
    """

    query_recorder: QueryRecorder
    """
    Stands in for RoboKudo and records what the demonstration asked.
    """


@pytest.fixture(scope="module")
def simulated_run() -> SimulatedRun:
    """
    :return: The demo run once in kinematic simulation, RoboKudo answering that it sees
        a small cup.
    """
    query_recorder = QueryRecorder(seen_objects=[ObjectDesignator(type="cup_small")])
    demonstration = demo.SayWhatIsSeenDemonstration(
        executor_type=KinematicallySimulatedPlanExecutor
    )
    with pytest.MonkeyPatch.context() as monkeypatch:
        monkeypatch.setattr(
            RoboKudoQuerying,
            "ask",
            lambda querying, requested: query_recorder.answer(requested=requested),
        )
        world = demonstration.run()
    return SimulatedRun(
        demonstration=demonstration, world=world, query_recorder=query_recorder
    )


# %% the demonstration


def test_robot_looks_at_the_spot_in_front_of_it(simulated_run: SimulatedRun) -> None:
    world = simulated_run.world
    demonstration = simulated_run.demonstration
    [hsrb] = world.get_semantic_annotations_by_type(HSRB)
    camera = hsrb.get_default_camera()
    look_target = Pose.from_xyz_rpy(
        x=demonstration.look_target_distance,
        z=demonstration.look_target_height,
        reference_frame=hsrb.root,
    )
    camera_P_target = world.transform(look_target.position, camera.root).to_np()[:3]
    camera_V_forward = camera.viewing_direction.to_np()[:3]
    np.testing.assert_allclose(
        camera_P_target / np.linalg.norm(camera_P_target),
        camera_V_forward / np.linalg.norm(camera_V_forward),
        atol=0.02,
    )


def test_robokudo_is_asked_once_for_any_object(simulated_run: SimulatedRun) -> None:
    assert simulated_run.query_recorder.requests == [ObjectDesignator()]


# %% the weights of the RoboKudo pipeline


def test_robokudo_pipeline_loads_the_weights_of_the_models_folder() -> None:
    assert AnalysisEngine().pretrained_model == str(ModelFile.ULTIMATE_MODEL_V8)


@pytest.mark.skipif(
    not ModelFile.ULTIMATE_MODEL_V8.exists(),
    reason="The YOLO weights are git-ignored and copied into the models folder by hand",
)
def test_weights_detect_a_small_cup() -> None:
    assert "cup_small" in YOLO(str(ModelFile.ULTIMATE_MODEL_V8)).names.values()
