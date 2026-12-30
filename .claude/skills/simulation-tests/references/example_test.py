"""
Tests for how firmly the HSR holds the milk carton it carries in MuJoCo.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import timedelta
from types import ModuleType

import numpy as np
import pytest

from semantic_digital_twin.adapters.multi_sim import MujocoSim
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.semantic_annotations import Milk
from semantic_digital_twin.world import World

from .test_hsr_mujoco_demo import hsr_demo, pytestmark  # noqa: F401

# %% watching the milk in the hand


@dataclass(kw_only=True)
class CarriedMilkRecorder:
    """
    Writes down where the milk is whenever the physics has moved it.
    """

    heights: list[float] = field(default_factory=list)
    """
    How high the milk is above the floor, in metres.
    """

    hand_P_milk: list[np.ndarray] = field(default_factory=list)
    """
    Where the milk is in the frame of the hand's tool, in metres.
    """

    def record(self, *, world: World) -> None:
        """
        :param world: The world the physics has just been copied into.
        """
        [milk] = world.get_semantic_annotations_by_type(semantic_annotation_type=Milk)
        [hsrb] = world.get_semantic_annotations_by_type(semantic_annotation_type=HSRB)
        tool = hsrb.all_arms[0].end_effector.tool_frame
        self.heights.append(
            world.compute_forward_kinematics_np(root=world.root, tip=milk.root)[2, 3]
        )
        self.hand_P_milk.append(
            world.compute_forward_kinematics_np(root=tool, tip=milk.root)[:3, 3]
        )

    def slide_while_lifted(self) -> float:
        """
        :return: How far the milk moved in the hand while it stood on nothing, along the
            axis it moved most, in metres.
        """
        lifted = np.asarray(self.heights) > self.heights[0] + 0.01
        return float(np.ptp(np.asarray(self.hand_P_milk)[lifted], axis=0).max())


@pytest.fixture
def carried_milk_recorder(monkeypatch: pytest.MonkeyPatch) -> CarriedMilkRecorder:
    """
    A recorder that every step of a simulation in this test is told about.
    """
    recorder = CarriedMilkRecorder()
    step_simulation = MujocoSim.step_simulation

    def step_and_record(simulation: MujocoSim, *, duration: timedelta) -> None:
        """
        Step the simulation as usual, and record what came of it.
        """
        step_simulation(simulation, duration=duration)
        recorder.record(world=simulation.world)

    monkeypatch.setattr(MujocoSim, "step_simulation", step_and_record)
    return recorder


# %% carrying the milk


def test_the_milk_hardly_slides_in_the_hand(
    hsr_demo: ModuleType,  # noqa: F811
    carried_milk_recorder: CarriedMilkRecorder,
):
    """
    It slides 3.0 mm, and 4.7 mm without the passes that remove the slip.
    """
    hsr_demo.MilkTransportDemonstration(headless=True).run()

    assert carried_milk_recorder.slide_while_lifted() < 0.004
