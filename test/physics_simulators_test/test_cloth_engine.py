"""
Tests for simulating the cloth of a MuJoCo scene with an engine of its own.
"""

from __future__ import annotations

from pathlib import Path

import mujoco
import numpy
import pytest
from typing_extensions import Iterator

from physics_simulators.base_simulator import SimulatorCallbackResult
from physics_simulators.cloth_engine import ClothMesh
from physics_simulators.exceptions import ClothNotFoundError
from physics_simulators.mujoco_simulator import MujocoSimulator

from .dataset.sinking_cloth_engine import SinkingClothEngine

# %% scene


def describe_cloth(*, name: str, first_corner_x: float) -> ClothMesh:
    """
    :param name: The name of a cloth of ``held_cloth.xml``.
    :param first_corner_x: Where its first corner lies along the x-axis.
    :return: The cloth's triangle.
    """
    return ClothMesh(
        name=name,
        vertices=numpy.array([[0.0, 0.0, 1.0], [0.1, 0.0, 1.0], [0.0, 0.1, 1.0]])
        + [first_corner_x, 0.0, 0.0],
        triangles=numpy.array([[0, 1, 2]]),
        areal_density=0.17,
        bending_rigidity=5e-6,
    )


@pytest.fixture
def engine() -> SinkingClothEngine:
    """
    :return: An engine whose cloth sinks evenly.
    """
    return SinkingClothEngine()


@pytest.fixture
def simulator(engine: SinkingClothEngine) -> Iterator[MujocoSimulator]:
    """
    :return: A running simulator of a hook and two cloths, which ``engine`` simulates.
    """
    simulator = MujocoSimulator(
        _headless=True,
        _step_size=1e-3,
        file_path=str(Path(__file__).parent / "dataset" / "held_cloth.xml"),
    )
    simulator.load_cloth_engine(
        cloth_engine=engine,
        cloths=[
            describe_cloth(name="cloth", first_corner_x=0.0),
            describe_cloth(name="other_cloth", first_corner_x=1.0),
        ],
    )
    simulator.start(simulate_in_thread=False, render_in_thread=False)
    yield simulator
    simulator.stop()


def read_positions(*, simulator: MujocoSimulator, name: str = "cloth") -> numpy.ndarray:
    """
    :param simulator: The simulator holding the cloth.
    :param name: The name of the cloth.
    :return: Where the simulator reports the vertices of the cloth.
    """
    return simulator.callbacks["get_flex_vertex_positions"](flex_name=name).result


def pin_first_corner(*, simulator: MujocoSimulator) -> SimulatorCallbackResult:
    """
    :param simulator: The simulator holding the hook and the cloth.
    :return: The result of pinning the corner of the cloth at the hook to it.
    """
    return simulator.callbacks["pin_flex_vertices"](
        flex_name="cloth",
        body_name="hook",
        body_P_centre=numpy.zeros(3),
        radius=0.01,
    )


# %% advancing


def test_the_cloth_is_simulated_along_with_the_scene(
    simulator: MujocoSimulator, engine: SinkingClothEngine
) -> None:
    """
    After 25 steps of the scene the cloth has made the two whole steps that fit in, and
    both the simulator and the drawn model hold it there.
    """
    start = read_positions(simulator=simulator)

    for _ in range(25):
        simulator.step()

    assert engine.simulated_time == pytest.approx(2 * engine.step_size)
    sunk = start - [0, 0, engine.sinking_speed * engine.simulated_time]
    assert read_positions(simulator=simulator) == pytest.approx(sunk)
    assert simulator._mj_model.flex_vert[: len(start)] == pytest.approx(sunk)


def test_the_cloth_continues_where_it_is_after_the_scene_was_rebuilt(
    simulator: MujocoSimulator, engine: SinkingClothEngine
) -> None:
    """
    Rebuilding the model neither moves the cloth nor lets go of it.
    """
    pin_first_corner(simulator=simulator)
    for _ in range(20):
        simulator.step()
    before = read_positions(simulator=simulator)

    simulator._mj_spec.worldbody.add_geom(size=[0.01, 0, 0])
    simulator._recompile()
    simulator.step()

    assert read_positions(simulator=simulator) == pytest.approx(before)
    assert len(engine.grips) == 1


def test_resetting_the_simulation_lays_the_cloth_back(
    simulator: MujocoSimulator, engine: SinkingClothEngine
) -> None:
    """
    A reset puts the cloth where it started, held by nothing.
    """
    start = read_positions(simulator=simulator)
    pin_first_corner(simulator=simulator)
    for _ in range(20):
        simulator.step()

    simulator.reset()

    assert read_positions(simulator=simulator) == pytest.approx(start)
    assert engine.grips == []


def test_a_restored_state_continues_as_it_did(
    simulator: MujocoSimulator, engine: SinkingClothEngine
) -> None:
    """
    From a captured moment on, the cloth moves the same way again.
    """
    model, data = simulator._mj_model, simulator._mj_data
    pin_first_corner(simulator=simulator)
    for _ in range(20):
        simulator.step()
    state = engine.capture_state()
    data_then = mujoco.MjData(model)
    mujoco.mj_copyData(data_then, model, data)
    for _ in range(20):
        simulator.step()
    first_run = read_positions(simulator=simulator)

    simulator.callbacks["unpin_flex_vertices"](flex_name="cloth")
    mujoco.mj_copyData(data, model, data_then)
    engine.restore_state(state=state, model=model, data=data)
    for _ in range(20):
        simulator.step()

    assert read_positions(simulator=simulator) == pytest.approx(first_run)


# %% holding


def test_a_pinned_vertex_follows_the_body_while_the_others_sink(
    simulator: MujocoSimulator, engine: SinkingClothEngine
) -> None:
    """
    Only the corner at the hook is held, and goes where the hook goes.
    """
    start = read_positions(simulator=simulator)

    result = pin_first_corner(simulator=simulator)
    simulator._mj_data.joint("hook_slide").qvel[0] = 1.0
    for _ in range(20):
        simulator.step()

    assert result.type is (
        SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_DATA
    )
    assert result.result.tolist() == [0]
    end = read_positions(simulator=simulator)
    assert end[0, 2] == pytest.approx(simulator._mj_data.body("hook").xpos[2])
    assert end[0, 2] > start[0, 2]
    assert numpy.all(end[1:, 2] < start[1:, 2])


def test_a_held_cloth_pulls_on_the_body_holding_it(
    simulator: MujocoSimulator, engine: SinkingClothEngine
) -> None:
    """
    The pull acts where the cloth is held: beside the body's centre it also turns it.
    """
    corner_beside_hook = numpy.array([1])
    engine.grip_vertices(
        cloth_name="cloth",
        body_name="hook",
        vertices=corner_beside_hook,
        model=simulator._mj_model,
        data=simulator._mj_data,
    )

    for _ in range(10):
        simulator.step()

    data = simulator._mj_data
    hook = simulator._mj_model.body("hook").id
    force = numpy.array([0.0, 0.0, -engine.vertex_weight])
    lever = engine.positions[corner_beside_hook[0]] - data.xipos[hook]
    assert data.xfrc_applied[hook, :3] == pytest.approx(force)
    assert data.xfrc_applied[hook, 3:] == pytest.approx(numpy.cross(lever, force))


def test_an_unpinned_cloth_sinks_and_no_longer_pulls(
    simulator: MujocoSimulator, engine: SinkingClothEngine
) -> None:
    """
    Unpinning lets go of every vertex of the cloth, and of the body that held it.
    """
    pin_first_corner(simulator=simulator)
    for _ in range(20):
        simulator.step()
    held_height = read_positions(simulator=simulator)[0, 2]

    result = simulator.callbacks["unpin_flex_vertices"](flex_name="cloth")
    for _ in range(20):
        simulator.step()

    assert result.type is (
        SimulatorCallbackResult.ResultType.SUCCESS_AFTER_EXECUTION_ON_DATA
    )
    assert read_positions(simulator=simulator)[0, 2] < held_height
    assert not simulator._mj_data.xfrc_applied.any()


def test_letting_go_of_one_cloth_keeps_hold_of_another(
    simulator: MujocoSimulator, engine: SinkingClothEngine
) -> None:
    """
    Each cloth is held and let go of on its own.
    """
    for name in ("cloth", "other_cloth"):
        engine.grip_vertices(
            cloth_name=name,
            body_name="hook",
            vertices=numpy.array([0]),
            model=simulator._mj_model,
            data=simulator._mj_data,
        )

    simulator.callbacks["unpin_flex_vertices"](flex_name="cloth")

    assert [grip.cloth_name for grip in engine.grips] == ["other_cloth"]
    assert engine.grips[0].vertices.tolist() == [
        engine.vertices_of(cloth_name="other_cloth").start
    ]


def test_a_cloth_the_engine_does_not_simulate_is_not_found(
    simulator: MujocoSimulator, engine: SinkingClothEngine
) -> None:
    """
    Asking for an unknown cloth names the cloths there are.
    """
    with pytest.raises(ClothNotFoundError) as raised:
        engine.vertices_of(cloth_name="towel")

    assert raised.value.known_cloth_names == ["cloth", "other_cloth"]
