"""
Tests for running worlds in the MuJoCo simulator, cloth among them.
"""

from __future__ import annotations

import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy
import pytest
from typing_extensions import Iterator

from physics_simulators.mujoco_simulator import (
    HeadlessGraphicsBackend,
    MujocoEnvironmentVariable,
    MujocoSimulator,
)
from physics_simulators.base_simulator import (
    SimulatorConstraints,
    SimulatorState,
    SimulatorCallbackResult,
)

resources_path = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "..",
    "..",
    "semantic_digital_twin",
    "resources",
    "mjcf",
)
headless = os.environ.get("CI", "false").lower() == "true"
# headless = False


class TestMujocoSimulator:
    file_path = os.path.join(resources_path, "floor.xml")
    headless = headless
    step_size = 1e-3

    @pytest.fixture
    def simulator(self):
        sim = MujocoSimulator(
            _headless=self.headless,
            _step_size=self.step_size,
            file_path=os.path.join(resources_path, "mjx_single_cube_no_mesh.xml"),
        )
        yield sim
        try:
            sim.stop()
        except Exception:
            pass

    def test_functions(self, simulator):
        simulator.start(simulate_in_thread=False, render_in_thread=True)

        key_id = None
        save_file_path = None

        for step in range(4000):
            if step < 1000:
                result = simulator.callbacks["get_all_body_names"]()
                assert isinstance(result, SimulatorCallbackResult)
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert result.result == [
                    "world",
                    "link0",
                    "link1",
                    "link2",
                    "link3",
                    "link4",
                    "link5",
                    "link6",
                    "link7",
                    "hand",
                    "left_finger",
                    "right_finger",
                    "floor",
                    "box",
                ]

                result = simulator.callbacks["get_all_joint_names"]()
                assert isinstance(result, SimulatorCallbackResult)
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert result.result == [
                    "joint1",
                    "joint2",
                    "joint3",
                    "joint4",
                    "joint5",
                    "joint6",
                    "joint7",
                    "finger_joint1",
                    "finger_joint2",
                ]

            if step == 1000 or step == 3000:
                result = simulator.callbacks["attach"](body_1_name="abc")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.FAILURE_BEFORE_EXECUTION_ON_MODEL
                )
                assert result.info == "Body 1 abc not found"

                result = simulator.callbacks["attach"](body_1_name="world")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.FAILURE_BEFORE_EXECUTION_ON_MODEL
                )
                assert result.info == "Body 1 and body 2 are the same"

                result = simulator.callbacks["attach"](body_1_name="box")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert result.info == "Body 1 box is already attached to body 2 world"

                result = simulator.callbacks["attach"](
                    body_1_name="box", body_2_name="hand"
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_MODEL
                )
                assert "Attached body 1 box to body 2 hand" in result.info

                result = simulator.callbacks["enable_contact"](
                    body_1_name="box", body_2_name="left_finger"
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_MODEL
                )

                result = simulator.enable_contact(
                    body_1_name="box", body_2_name="right_finger"
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_MODEL
                )

                result = simulator.callbacks["attach"](
                    body_1_name="box", body_2_name="hand"
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert result.info == "Body 1 box is already attached to body 2 hand"

            if step == 1200:
                result = simulator.callbacks["get_joint_value"](joint_name="joint1")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert isinstance(result.result, float)
                joint1_value = result.result

                result = simulator.callbacks["get_joints_values"](
                    joint_names=["joint1", "joint2"]
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert isinstance(result.result, dict)
                assert len(result.result) == 2
                assert "joint1" in result.result
                assert isinstance(result.result["joint1"], float)
                assert "joint2" in result.result
                assert isinstance(result.result["joint2"], float)
                assert joint1_value == result.result["joint1"]

                result = simulator.callbacks["get_body_position"](body_name="box")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert isinstance(result.result, numpy.ndarray)
                box_position = result.result

                result = simulator.callbacks["get_body_quaternion"](body_name="box")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert isinstance(result.result, numpy.ndarray)
                box_quaternion = result.result

                result = simulator.callbacks["get_bodies_positions"](
                    body_names=["box", "link0"]
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert isinstance(result.result, dict)
                assert len(result.result) == 2
                assert "box" in result.result
                assert isinstance(result.result["box"], numpy.ndarray)
                assert "link0" in result.result
                assert isinstance(result.result["link0"], numpy.ndarray)
                assert numpy.allclose(box_position, result.result["box"])

                result = simulator.callbacks["get_bodies_quaternions"](
                    body_names=["box", "link0"]
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert isinstance(result.result, dict)
                assert len(result.result) == 2
                assert "box" in result.result
                assert isinstance(result.result["box"], numpy.ndarray)
                assert "link0" in result.result
                assert isinstance(result.result["link0"], numpy.ndarray)
                assert numpy.allclose(box_quaternion, result.result["box"])

            if step == 800:
                box_position = numpy.array([0.7, 0.0, 1.0])
                result = simulator.callbacks["set_body_position"](
                    body_name="box", position=box_position
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_DATA
                )

                result = simulator.callbacks["get_body_position"](body_name="box")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert isinstance(result.result, numpy.ndarray)
                assert numpy.allclose(box_position, result.result)

                box_position = numpy.array([0.7, 0.0, 2.0])
                result = simulator.callbacks["set_bodies_positions"](
                    bodies_positions={"box": box_position}
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_DATA
                )

                result = simulator.callbacks["get_body_position"](body_name="box")
                assert numpy.allclose(box_position, result.result)

                box_quaternion = numpy.array([0.707, 0.707, 0.0, 0.0])
                box_quaternion /= numpy.linalg.norm(box_quaternion)
                result = simulator.callbacks["set_body_quaternion"](
                    body_name="box", quaternion=box_quaternion
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_DATA
                )

                result = simulator.callbacks["get_body_quaternion"](body_name="box")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert isinstance(result.result, numpy.ndarray)
                assert numpy.allclose(box_quaternion, result.result)

                box_quaternion = numpy.array([0.707, 0.0, 0.707, 0.0])
                box_quaternion /= numpy.linalg.norm(box_quaternion)
                result = simulator.callbacks["set_bodies_quaternions"](
                    bodies_quaternions={"box": box_quaternion}
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_DATA
                )

                result = simulator.callbacks["get_body_quaternion"](body_name="box")
                assert numpy.allclose(box_quaternion, result.result)

                joint1_value = 0.3
                result = simulator.callbacks["set_joint_value"](
                    joint_name="joint1", value=joint1_value
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_DATA
                )

                result = simulator.callbacks["get_joint_value"](joint_name="joint1")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert isinstance(result.result, float)
                assert result.result == pytest.approx(joint1_value, abs=1e-3)

                joints_values = {"joint1": joint1_value, "joint2": 0.5}
                result = simulator.callbacks["set_joints_values"](
                    joints_values=joints_values
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_DATA
                )

                result = simulator.callbacks["get_joints_values"](
                    joint_names=["joint1", "joint2"]
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert isinstance(result.result, dict)
                assert len(result.result) == 2
                assert "joint1" in result.result
                assert isinstance(result.result["joint1"], float)
                assert "joint2" in result.result
                assert isinstance(result.result["joint2"], float)
                assert result.result["joint1"] == pytest.approx(joint1_value, abs=1e-3)

            if step == 1550:
                result = simulator.callbacks["save"](key_name="step_1550")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                key_id = result.result

                result = simulator.callbacks["load"](key_id=key_id)
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_DATA
                )
                assert result.result == key_id

            if step == 1570:
                save_file_path = os.path.join(resources_path, "../output/step_1570.xml")
                os.makedirs(os.path.dirname(save_file_path), exist_ok=True)

                result = simulator.callbacks["save"](
                    file_path=save_file_path, key_name="step_1570"
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                key_id = result.result

                result = simulator.callbacks["load"](
                    file_path=save_file_path, key_id=key_id
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_DATA
                )
                assert result.result == key_id

            if step == 2000 or step == 4000:
                result = simulator.callbacks["detach"](body_name="abc")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.FAILURE_BEFORE_EXECUTION_ON_MODEL
                )
                assert result.info == "Body abc not found"

                result = simulator.callbacks["detach"](body_name="world")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert result.info == "Body world is already detached"

                result = simulator.callbacks["detach"](body_name="box")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_MODEL
                )
                assert result.info == "Detached body box from body hand"

                result = simulator.callbacks["detach"](body_name="box")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert result.info == "Body box is already detached"

            if step == 8000:
                result = simulator.callbacks["get_contact_bodies"](body_name="abc")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.FAILURE_WITHOUT_EXECUTION
                )
                assert result.info == "Body abc not found"

                result = simulator.callbacks["get_contact_bodies"](body_name="hand")
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert isinstance(result.result, set)

            if step == 100:
                result = simulator.callbacks["get_contact_points"](body_names=["abc"])
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.FAILURE_WITHOUT_EXECUTION
                )
                assert result.info == "Body abc not found"

                result = simulator.callbacks["get_contact_points"](
                    body_names=["box", "hand"]
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert isinstance(result.result, list)
                assert len(result.result) == 0

                result = simulator.callbacks["get_contact_points"](body_names=["world"])
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert isinstance(result.result, list)
                assert len(result.result) == 4

            if step == 500 and mujoco.mj_version() < 3005000:
                result = simulator.callbacks["ray_test"](
                    ray_from_position=[0.7, 0.0, 1.0],
                    ray_to_position=[0.7, 0.0, 0.0],
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )

                result = simulator.callbacks["ray_test"](
                    ray_from_position=[0.7, 0.0, 0.2],
                    ray_to_position=[0.7, 0.0, 0.0],
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )

                result = simulator.callbacks["ray_test_batch"](
                    ray_from_position=[0.7, 0.0, 0.2],
                    ray_to_positions=[[0.7, 0.0, 1.0], [0.7, 0.0, 0.0]],
                )
                assert (
                    result.type
                    is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
                )
                assert result.result[1]["hit_position"][2] == pytest.approx(
                    0.0599, abs=1e-3
                )

            simulator.step()
            time.sleep(0.001)

        simulator.stop()

    def test_set_geom_friction_overrides_the_model_value(self, simulator):
        """
        set_geom_friction must write directly into the compiled MuJoCo model, so a
        subsequent get_geom_friction observes the new value -- no simulation step is
        needed, since friction is a static model property rather than simulation state.
        """
        new_friction = numpy.array([1.5, 0.05, 0.0005])

        result = simulator.callbacks["set_geom_friction"](
            geom_name="box", friction=new_friction
        )
        assert (
            result.type
            is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_DATA
        )

        result = simulator.callbacks["get_geom_friction"](geom_name="box")
        assert (
            result.type is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
        )
        assert numpy.allclose(result.result, new_friction)

    def test_set_geom_friction_fails_for_unknown_geom(self, simulator):
        """
        set_geom_friction must report failure rather than raising or silently doing
        nothing when the requested geom does not exist in the model.
        """
        result = simulator.callbacks["set_geom_friction"](
            geom_name="this_geom_does_not_exist", friction=numpy.array([1.0, 0.0, 0.0])
        )
        assert (
            result.type is SimulatorCallbackResult.ResultType.FAILURE_WITHOUT_EXECUTION
        )

    # %% actuator control

    def test_set_actuator_control_hands_the_actuator_a_new_set_point(self, simulator):
        """
        set_actuator_control must write the value into the actuator's own control input,
        so a subsequent get_actuator reads it back -- without moving the joint outright
        the way set_joint_value does.
        """
        set_point = 0.5

        result = simulator.callbacks["set_actuator_control"](
            actuator_name="actuator1", value=set_point
        )
        assert (
            result.type
            is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_DATA
        )

        actuator = simulator.callbacks["get_actuator"](actuator_name="actuator1")
        assert actuator.result.ctrl[0] == set_point

    def test_set_actuator_control_reports_an_already_reached_set_point(self, simulator):
        simulator.callbacks["set_actuator_control"](
            actuator_name="actuator1", value=0.5
        )

        result = simulator.callbacks["set_actuator_control"](
            actuator_name="actuator1", value=0.5
        )
        assert (
            result.type is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
        )

    def test_set_actuator_control_fails_for_unknown_actuator(self, simulator):
        result = simulator.callbacks["set_actuator_control"](
            actuator_name="this_actuator_does_not_exist", value=0.5
        )
        assert (
            result.type is SimulatorCallbackResult.ResultType.FAILURE_WITHOUT_EXECUTION
        )


class TestMujocoSimulatorComplex:
    file_path = os.path.join(resources_path, "mjx_single_cube_no_mesh.xml")
    Simulator = MujocoSimulator
    headless = headless
    step_size = 5e-4

    def make_simulator(self, headless=None):
        if headless is None:
            headless = self.headless
        return MujocoSimulator(
            _headless=headless,
            _step_size=self.step_size,
            file_path=self.file_path,
        )

    def test_running_in_10s_in_1(self):
        simulator = self.make_simulator()
        try:
            constraints = SimulatorConstraints(max_real_time=10.0)
            simulator.start(
                constraints=constraints,
                simulate_in_thread=True,
                render_in_thread=True,
            )
            while simulator.state != SimulatorState.STOPPED:
                time.sleep(1)
            assert simulator.state is SimulatorState.STOPPED
        finally:
            try:
                simulator.stop()
            except Exception:
                pass

    def test_running_in_10s_2(self):
        simulator = self.make_simulator()
        try:
            constraints = SimulatorConstraints(max_real_time=10.0)
            simulator.start(
                constraints=constraints,
                simulate_in_thread=True,
                render_in_thread=False,
            )
            while simulator.state != SimulatorState.STOPPED:
                time.sleep(1)
            assert simulator.state is SimulatorState.STOPPED
        finally:
            try:
                simulator.stop()
            except Exception:
                pass

    def test_running_in_10s_3(self):
        simulator = self.make_simulator()
        try:
            constraints = SimulatorConstraints(max_real_time=10.0)
            simulator.start(
                constraints=constraints,
                simulate_in_thread=False,
                render_in_thread=True,
            )
            while simulator.state != SimulatorState.STOPPED:
                simulator.step()
                time.sleep(0.001)
                if simulator.current_number_of_steps == 10000:
                    simulator.stop()
            assert simulator.state is SimulatorState.STOPPED
        finally:
            try:
                simulator.stop()
            except Exception:
                pass

    def test_running_in_10s_4(self):
        simulator = self.make_simulator()
        try:
            constraints = SimulatorConstraints(max_real_time=10.0)
            simulator.start(
                constraints=constraints,
                simulate_in_thread=False,
                render_in_thread=False,
            )
            while simulator.state != SimulatorState.STOPPED:
                simulator.step()
                simulator.render()
                time.sleep(0.001)
                if simulator.current_number_of_steps == 10000:
                    simulator.stop()
            assert simulator.state is SimulatorState.STOPPED
        finally:
            try:
                simulator.stop()
            except Exception:
                pass

    def test_running_2_simulators(self):
        simulator1 = self.make_simulator(headless=self.headless)
        simulator2 = self.make_simulator(headless=True)
        simulator3 = self.make_simulator(headless=True)

        try:
            simulator1.start(simulate_in_thread=False, render_in_thread=True)
            simulator2.start(simulate_in_thread=False)
            simulator3.start(simulate_in_thread=False)

            for _ in range(10000):
                simulator1.step()
                simulator2.step()
                simulator3.step()

            simulator1.stop()
            simulator2.stop()
            simulator3.stop()

            assert simulator1.state is SimulatorState.STOPPED
            assert simulator2.state is SimulatorState.STOPPED
            assert simulator3.state is SimulatorState.STOPPED
        finally:
            for sim in (simulator1, simulator2, simulator3):
                try:
                    sim.stop()
                except Exception:
                    pass


class TestClothSimulation:
    """
    A cloth is a flex whose vertices the simulator reports, solved with the solver the
    simulator is configured with.
    """

    file_path = os.path.join(resources_path, "cloth_grid.xml")

    @pytest.fixture
    def simulator(self) -> Iterator[MujocoSimulator]:
        """
        :return: A simulator of a cloth grid, configured to solve with conjugate gradients.
        """
        sim = MujocoSimulator(
            _headless=True,
            file_path=self.file_path,
            config={"solver": mujoco.mjtSolver.mjSOL_CG},
        )
        yield sim
        sim.stop()

    def test_the_configured_solver_solves_the_model(
        self, *, simulator: MujocoSimulator
    ) -> None:
        """
        The solver named in the configuration is the one the compiled model uses.
        """
        assert simulator._mj_model.opt.solver == mujoco.mjtSolver.mjSOL_CG

    def test_flex_vertex_positions_are_where_the_flex_was_laid_out(
        self, *, simulator: MujocoSimulator
    ) -> None:
        """
        Every vertex of the grid is reported, at the height the grid was laid out at.
        """
        flexcomp = ET.parse(self.file_path).getroot().find(".//flexcomp")
        column_count, row_count, _ = map(int, flexcomp.get("count").split())
        _, _, height = map(float, flexcomp.get("pos").split())
        simulator.start(simulate_in_thread=False, render_in_thread=False)
        simulator.step()

        result = simulator.callbacks["get_flex_vertex_positions"](flex_name="cloth")

        assert (
            result.type is SimulatorCallbackResult.ResultType.SUCCESS_WITHOUT_EXECUTION
        )
        assert result.result.shape == (column_count * row_count, 3)
        assert numpy.allclose(result.result[:, 2], height, atol=1e-4)

    def test_flex_vertex_positions_fail_for_unknown_flex(
        self, *, simulator: MujocoSimulator
    ) -> None:
        """
        Asking for a flex the model lacks reports a failure instead of raising.
        """
        result = simulator.callbacks["get_flex_vertex_positions"](
            flex_name="this_flex_does_not_exist"
        )

        assert (
            result.type is SimulatorCallbackResult.ResultType.FAILURE_WITHOUT_EXECUTION
        )

    def test_a_pinned_vertex_stays_with_the_body_while_the_rest_of_the_cloth_falls(
        self, *, simulator: MujocoSimulator
    ) -> None:
        """
        Only the vertex at the centre, given in the hook's turned frame and away from
        the hook, is pinned, and it holds where it was pinned while the vertices left
        free fall.
        """
        radius = 0.01
        simulator.start(simulate_in_thread=False, render_in_thread=False)
        simulator.step()
        start = simulator.callbacks["get_flex_vertex_positions"](
            flex_name="cloth"
        ).result
        hook = simulator._mj_data.body("hook")
        centre_vertex = numpy.argmax(
            numpy.linalg.norm(start - hook.xpos, axis=1) > 2 * radius
        )
        hook_P_centre = hook.xmat.reshape(3, 3).T @ (start[centre_vertex] - hook.xpos)
        within_reach = numpy.arange(len(start)) == centre_vertex

        result = simulator.callbacks["pin_flex_vertices"](
            flex_name="cloth",
            body_name="hook",
            body_P_centre=hook_P_centre,
            radius=radius,
        )
        for _ in range(250):
            simulator.step()
        end = simulator.callbacks["get_flex_vertex_positions"](flex_name="cloth").result

        assert (
            result.type
            is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_MODEL
        )
        assert result.result.tolist() == numpy.flatnonzero(within_reach).tolist()
        # a weld is soft, so the cloth swinging from the vertex pulls it a few millimetres
        assert numpy.allclose(end[within_reach], start[within_reach], atol=5e-3)
        assert numpy.all(end[~within_reach, 2] < start[~within_reach, 2])

    @pytest.mark.parametrize(
        "flex_name, body_name, radius",
        [
            ("this_flex_does_not_exist", "hook", 0.01),
            ("cloth", "this_body_does_not_exist", 0.01),
            ("cloth", "hook", 0.001),
        ],
    )
    def test_pinning_fails_without_a_flex_a_body_or_a_vertex_within_the_radius(
        self,
        *,
        simulator: MujocoSimulator,
        flex_name: str,
        body_name: str,
        radius: float,
    ) -> None:
        """
        Pinning reports a failure, and pins nothing, when the flex or the body is
        missing, or when no vertex lies within the radius.
        """
        simulator.start(simulate_in_thread=False, render_in_thread=False)
        simulator.step()
        equality_count = simulator._mj_model.neq

        result = simulator.callbacks["pin_flex_vertices"](
            flex_name=flex_name,
            body_name=body_name,
            body_P_centre=numpy.zeros(3),
            radius=radius,
        )

        assert (
            result.type is SimulatorCallbackResult.ResultType.FAILURE_WITHOUT_EXECUTION
        )
        assert simulator._mj_model.neq == equality_count


class TestWelding:
    """
    A body welded to another follows it as if held by it.
    """

    file_path = os.path.join(resources_path, "box_beside_a_hand.xml")

    @pytest.fixture
    def simulator(self) -> Iterator[MujocoSimulator]:
        """
        :return: A started simulator of a free box beside a hand that stays where it is.
        """
        sim = MujocoSimulator(_headless=True, file_path=self.file_path)
        sim.start(simulate_in_thread=False, render_in_thread=False)
        sim.step()
        yield sim
        sim.stop()

    def test_a_welded_body_stays_where_it_was_welded_instead_of_falling(
        self, *, simulator: MujocoSimulator
    ) -> None:
        """
        The box keeps its position and its orientation where it was welded to the hand,
        away from and turned against the hand, instead of falling.
        """
        box = simulator._mj_data.body("box")
        start_position, start_orientation = box.xpos.copy(), box.xquat.copy()

        result = simulator.callbacks["weld_bodies"](
            body_name="hand", held_body_name="box"
        )
        for _ in range(250):
            simulator.step()

        assert (
            result.type
            is SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_MODEL
        )
        # a weld is soft, so the weight of the box pulls it a few millimetres
        assert numpy.allclose(box.xpos, start_position, atol=5e-3)
        assert abs(numpy.dot(box.xquat, start_orientation)) == pytest.approx(
            1.0, abs=1e-4
        )

    @pytest.mark.parametrize(
        "body_name, held_body_name",
        [("this_body_does_not_exist", "box"), ("hand", "this_body_does_not_exist")],
    )
    def test_welding_fails_without_either_body(
        self, *, simulator: MujocoSimulator, body_name: str, held_body_name: str
    ) -> None:
        """
        Welding reports a failure, and welds nothing, when either body is missing.
        """
        equality_count = simulator._mj_model.neq

        result = simulator.callbacks["weld_bodies"](
            body_name=body_name, held_body_name=held_body_name
        )

        assert (
            result.type is SimulatorCallbackResult.ResultType.FAILURE_WITHOUT_EXECUTION
        )
        assert simulator._mj_model.neq == equality_count


class TestOffscreenRenderingAvailability:
    """
    Whether offscreen rendering can be attempted depends on the process's OpenGL setup.
    """

    @pytest.fixture(autouse=True)
    def no_graphics_environment(self, monkeypatch):
        monkeypatch.delenv(MujocoEnvironmentVariable.GRAPHICS_BACKEND, raising=False)
        monkeypatch.delenv(MujocoEnvironmentVariable.DISPLAY, raising=False)

    def test_unavailable_without_backend_or_display(self):
        assert not MujocoSimulator.offscreen_rendering_available()

    @pytest.mark.parametrize("backend", list(HeadlessGraphicsBackend))
    def test_available_with_headless_backend(self, monkeypatch, backend):
        monkeypatch.setenv(MujocoEnvironmentVariable.GRAPHICS_BACKEND, backend)

        assert MujocoSimulator.offscreen_rendering_available()

    def test_unavailable_with_windowed_backend_and_no_display(self, monkeypatch):
        monkeypatch.setenv(MujocoEnvironmentVariable.GRAPHICS_BACKEND, "glfw")

        assert not MujocoSimulator.offscreen_rendering_available()

    def test_available_with_display(self, monkeypatch):
        monkeypatch.setenv(MujocoEnvironmentVariable.DISPLAY, ":1")

        assert MujocoSimulator.offscreen_rendering_available()


# %% closing the viewer


@pytest.mark.skipif(
    headless or MujocoEnvironmentVariable.DISPLAY not in os.environ,
    reason="Needs a display to open the viewer on.",
)
def test_a_process_ends_cleanly_right_after_stopping_a_simulation_with_a_viewer():
    script = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "scripts",
        "stop_a_simulation_with_a_viewer.py",
    )

    finished = subprocess.run(
        [
            sys.executable,
            script,
            os.path.join(resources_path, "mjx_single_cube_no_mesh.xml"),
        ],
        timeout=120,
    )

    assert finished.returncode == 0
