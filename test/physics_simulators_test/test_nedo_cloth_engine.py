"""
Tests for simulating cloth with NeDO.

They need an NVIDIA GPU, the ``nedo`` package and its weights, the latter named by the
environment variable ``NEDO_CHECKPOINT``, and are skipped without them;
``test_cloth_engine.py`` covers how any engine works along with MuJoCo.
"""

from __future__ import annotations

import os
from pathlib import Path

import mujoco
import numpy
import pytest
import trimesh

from physics_simulators.cloth_engine import ClothMesh
from physics_simulators.mujoco_simulator import MujocoSimulator

torch = pytest.importorskip("torch")
pytest.importorskip("nedo")
checkpoint = os.environ.get("NEDO_CHECKPOINT")
if checkpoint is None or not torch.cuda.is_available():
    pytest.skip(
        "needs a GPU and the weights of NeDO in NEDO_CHECKPOINT",
        allow_module_level=True,
    )

nedo_cloth_engine = pytest.importorskip("physics_simulators.nedo_cloth_engine")

# %% scene


def create_sheet(
    *, name: str = "cloth", height: float = 1.0, subdivisions: int = 4
) -> ClothMesh:
    """
    :param name: The name of the cloth.
    :param height: How high it lies, in metres.
    :param subdivisions: How often its triangles are split.
    :return: A square of cloth of 30 cm.
    """
    square = trimesh.Trimesh(
        vertices=[
            [-0.15, -0.15, 0],
            [0.15, -0.15, 0],
            [0.15, 0.15, 0],
            [-0.15, 0.15, 0],
        ],
        faces=[[0, 1, 2], [0, 2, 3]],
    )
    for _ in range(subdivisions):
        square = square.subdivide()
    return ClothMesh(
        name=name,
        vertices=square.vertices + [0, 0, height],
        triangles=square.faces,
        areal_density=0.2,
        bending_rigidity=5e-6,
    )


def simulate(
    *, tmp_path: Path, cloths: list[ClothMesh], table: dict[str, object] | None = None
) -> MujocoSimulator:
    """
    :param tmp_path: Where the scene is written.
    :param cloths: The cloths in the scene.
    :param table: What the geom below the cloth is made of, or ``None`` for no geom.
    :return: A running simulator of the scene, whose cloth NeDO simulates.
    """
    specification = mujoco.MjSpec()
    specification.worldbody.add_body(name="hook", pos=[0, 0, 1])
    specification.add_key(name="home")
    if table is not None:
        specification.worldbody.add_geom(name="table", **table)
    for cloth in cloths:
        specification.add_flex(
            name=cloth.name,
            dim=2,
            vertbody=["world"],
            vert=cloth.vertices.flatten().tolist(),
            elem=cloth.triangles.flatten().tolist(),
            contype=0,
            conaffinity=0,
            selfcollide=mujoco.mjtFlexSelf.mjFLEXSELF_NONE,
        )
    specification.compile()
    scene = tmp_path / "scene.xml"
    specification.to_file(str(scene))
    simulator = MujocoSimulator(_headless=True, _step_size=2e-3, file_path=str(scene))
    simulator.load_cloth_engine(
        cloth_engine=nedo_cloth_engine.NedoClothEngine(
            checkpoint_path=Path(checkpoint)
        ),
        cloths=cloths,
    )
    simulator.start(simulate_in_thread=False, render_in_thread=False)
    return simulator


def advance(*, simulator: MujocoSimulator, seconds: float) -> None:
    """
    :param simulator: The simulator to step.
    :param seconds: How much simulated time to step it by.
    """
    for _ in range(round(seconds / simulator.step_size)):
        simulator.step()


# %% touching


@pytest.mark.parametrize(
    "table",
    [
        {
            "type": mujoco.mjtGeom.mjGEOM_BOX,
            "size": [0.3, 0.3, 0.02],
            "pos": [0, 0, 0.97],
        },
        {"type": mujoco.mjtGeom.mjGEOM_PLANE, "size": [0, 0, 1], "pos": [0, 0, 0.99]},
        {
            "type": mujoco.mjtGeom.mjGEOM_CYLINDER,
            "size": [0.3, 0.02, 0],
            "pos": [0, 0, 0.97],
        },
    ],
    ids=["box", "plane", "cylinder"],
)
def test_cloth_comes_to_rest_on_what_is_below(
    tmp_path: Path, table: dict[str, object]
) -> None:
    """
    A sheet dropped from 1 cm above a flat top lies on it, unstretched, and is then left
    as it lies.
    """
    simulator = simulate(tmp_path=tmp_path, cloths=[create_sheet()], table=table)

    advance(simulator=simulator, seconds=2.5)

    engine = simulator.cloth_engine
    assert engine.positions[:, 2] == pytest.approx(
        0.99, abs=2 * engine.contact_distance
    )
    assert numpy.ptp(engine.positions[:, :2], axis=0) == pytest.approx(0.3, abs=2e-3)
    at_rest = engine.positions
    advance(simulator=simulator, seconds=0.1)
    assert engine.positions is at_rest
    simulator.stop()


def test_cloths_lie_on_top_of_each_other(tmp_path: Path) -> None:
    """
    The upper of two sheets dropped onto a table ends up above the lower one everywhere.
    """
    simulator = simulate(
        tmp_path=tmp_path,
        cloths=[create_sheet(name="lower"), create_sheet(name="upper", height=1.02)],
        table={
            "type": mujoco.mjtGeom.mjGEOM_BOX,
            "size": [0.3, 0.3, 0.02],
            "pos": [0, 0, 0.97],
        },
    )

    advance(simulator=simulator, seconds=1.5)

    engine = simulator.cloth_engine
    lower = engine.positions[engine.vertices_of(cloth_name="lower")]
    upper = engine.positions[engine.vertices_of(cloth_name="upper")]
    assert upper[:, 2].min() > lower[:, 2].max()
    assert upper[:, 2].max() < 1.0
    simulator.stop()


# %% weight and stiffness


def test_free_cloth_falls_like_anything_else(tmp_path: Path) -> None:
    """
    With nothing below, the sheet falls as far as gravity takes it in that time.
    """
    simulator = simulate(tmp_path=tmp_path, cloths=[create_sheet()])
    engine = simulator.cloth_engine

    advance(simulator=simulator, seconds=0.2)

    gravity = -simulator._mj_model.opt.gravity[2]
    fallen = 1.0 - engine.positions[:, 2]
    # stepping implicitly falls half a step further than the exact parabola
    assert fallen == pytest.approx(
        gravity
        * engine.simulated_time
        * (engine.simulated_time + engine.step_size)
        / 2,
        rel=0.01,
    )
    simulator.stop()


def test_hanging_cloth_pulls_with_its_weight(tmp_path: Path) -> None:
    """
    Over time, the pull of a swinging sheet makes up for its weight and for the change
    of its momentum, and for nothing else.
    """
    cloth = create_sheet()
    simulator = simulate(tmp_path=tmp_path, cloths=[cloth])
    engine = simulator.cloth_engine
    result = simulator.callbacks["pin_flex_vertices"](
        flex_name=cloth.name,
        body_name="hook",
        body_P_centre=cloth.vertices[0] - [0, 0, 1],
        radius=0.03,
    )
    hook = simulator._mj_model.body("hook").id
    step_count = round(3.0 / simulator.step_size)
    pull = 0.0
    for _ in range(step_count):
        simulator.step()
        pull -= simulator._mj_data.xfrc_applied[hook, 2] / step_count

    vertex_masses = engine._model.vertex_mass.cpu().numpy()
    weight = 9.81 * vertex_masses.sum()
    momentum = (vertex_masses * engine.velocities[:, 2]).sum()
    assert len(result.result) > 1
    assert weight == pytest.approx(9.81 * cloth.areal_density * 0.3**2, rel=1e-3)
    assert pull == pytest.approx(weight + momentum / 3.0, rel=0.1)
    simulator.stop()


@pytest.mark.parametrize("subdivisions", [4, 5])
def test_bending_takes_the_energy_of_the_cloths_rigidity(
    tmp_path: Path, subdivisions: int
) -> None:
    """
    Rolling a sheet up takes half its rigidity times the squared curvature per area,
    however finely it is meshed.
    """
    cloth = create_sheet(subdivisions=subdivisions)
    simulator = simulate(tmp_path=tmp_path, cloths=[cloth])
    engine = simulator.cloth_engine
    radius = 0.1
    angles = cloth.vertices[:, 0] / radius
    rolled = numpy.stack(
        [
            radius * numpy.sin(angles),
            cloth.vertices[:, 1],
            1.0 - radius * numpy.cos(angles),
        ],
        axis=1,
    )
    positions = engine._to_nedo_points(rolled)

    _, terms = engine._solver.energy.evaluate(
        positions, positions, positions, cloth_pairs=None
    )

    area = 0.3**2
    assert float(terms["bending"]) == pytest.approx(
        cloth.bending_rigidity * area / (2 * radius**2), rel=0.1
    )
    simulator.stop()


# %% layers


def test_layers_that_cross_at_the_start_are_separated(tmp_path: Path) -> None:
    """
    A vertex pushed through the sheet below it is put back above before it starts.
    """
    lower, upper = create_sheet(name="lower"), create_sheet(name="upper", height=1.01)
    middle = numpy.linalg.norm(upper.vertices[:, :2], axis=1).argmin()
    upper.vertices[middle, 2] = 0.995

    simulator = simulate(tmp_path=tmp_path, cloths=[lower, upper])

    engine = simulator.cloth_engine
    start = engine.positions[engine.vertices_of(cloth_name="upper")]
    assert start[middle, 2] > lower.vertices[:, 2].max()
    simulator.stop()
