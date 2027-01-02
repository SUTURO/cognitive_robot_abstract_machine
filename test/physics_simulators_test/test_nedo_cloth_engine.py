"""
Tests for simulating cloth with NeDO.

They need an NVIDIA GPU, the ``nedo`` package and its weights, the latter named by the
environment variable ``NEDO_CHECKPOINT``, and are skipped without them;
``test_cloth_engine.py`` covers how any engine works along with MuJoCo.
"""

from __future__ import annotations

import os
from dataclasses import replace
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
    *,
    tmp_path: Path,
    cloths: list[ClothMesh],
    table: dict[str, object] | None = None,
    table_friction: float | None = None,
    finger: list[float] | None = None,
) -> MujocoSimulator:
    """
    :param tmp_path: Where the scene is written.
    :param cloths: The cloths in the scene.
    :param table: What the geom below the cloth is made of, or ``None`` for no geom.
    :param table_friction: The friction coefficient between cloth and that geom, or
        ``None`` for the engine's own.
    :param finger: Where a palm that slides up and down is, with a cube of 4 cm as its
        finger that slides sideways, or ``None`` for no such hand.
    :return: A running simulator of the scene, whose cloth NeDO simulates.
    """
    specification = mujoco.MjSpec()
    specification.worldbody.add_body(name="hook", pos=[0, 0, 1])
    if finger is not None:
        palm = specification.worldbody.add_body(name="palm", pos=finger, gravcomp=1)
        palm.add_joint(name="palm", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, 1])
        palm.add_geom(
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=[0.01, 0.01, 0.01],
            pos=[0, 0, 0.1],
        )
        body = palm.add_body(name="finger", gravcomp=1)
        body.add_joint(name="finger", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 1, 0])
        body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.02, 0.02, 0.02])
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
            checkpoint_path=Path(checkpoint),
            friction_of_bodies=(
                {} if table_friction is None else {"world": table_friction}
            ),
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


def simulate_on_slope(
    *, tmp_path: Path, slope: float, friction: float | None = None
) -> tuple[MujocoSimulator, numpy.ndarray]:
    """
    :param tmp_path: Where the scene is written.
    :param slope: The angle of the slope the cloth lies on, in radians.
    :param friction: The friction coefficient between cloth and slope, or ``None`` for
        the engine's own.
    :return: A running simulator of the scene and the direction straight down the slope.
    """
    normal = numpy.array([numpy.sin(slope), 0, numpy.cos(slope)])
    downhill = numpy.array([numpy.cos(slope), 0, -numpy.sin(slope)])
    cloth = create_sheet(height=0)
    across = numpy.array([0, 1, 0])
    vertices = cloth.vertices @ numpy.array([downhill, across, normal])
    simulator = simulate(
        tmp_path=tmp_path,
        cloths=[replace(cloth, vertices=vertices + [0, 0, 1] + 0.002 * normal)],
        table={
            "type": mujoco.mjtGeom.mjGEOM_BOX,
            "size": [2.0, 0.5, 0.02],
            "pos": [0, 0, 1] - 0.02 * normal,
            "quat": [numpy.cos(slope / 2), 0, numpy.sin(slope / 2), 0],
        },
        table_friction=friction,
    )
    return simulator, downhill


def test_friction_holds_cloth_on_a_gentle_slope(tmp_path: Path) -> None:
    """
    Cloth pulled by less than friction can hold stays where it is.
    """
    simulator, downhill = simulate_on_slope(
        tmp_path=tmp_path, slope=numpy.radians(15.0)
    )
    advance(simulator=simulator, seconds=0.2)
    start = simulator.cloth_engine.positions.mean(axis=0)

    advance(simulator=simulator, seconds=3.0)

    distance = (simulator.cloth_engine.positions.mean(axis=0) - start) @ downhill
    assert distance == pytest.approx(0, abs=2e-3)


def test_cloth_slides_down_a_steep_slope(tmp_path: Path) -> None:
    """
    On a slope steeper than friction can hold, the cloth speeds up by the difference.
    """
    slope = numpy.radians(35.0)
    simulator, downhill = simulate_on_slope(tmp_path=tmp_path, slope=slope)
    engine = simulator.cloth_engine
    gravity = -simulator._mj_model.opt.gravity[2]
    acceleration = gravity * (numpy.sin(slope) - engine.friction * numpy.cos(slope))
    duration = 0.5
    start = engine.positions.mean(axis=0)

    advance(simulator=simulator, seconds=duration)

    distance = (engine.positions.mean(axis=0) - start) @ downhill
    assert distance == pytest.approx(acceleration * duration**2 / 2, rel=0.1)


@pytest.mark.parametrize("friction", [0.1, 0.3])
def test_a_body_can_have_friction_of_its_own(tmp_path: Path, friction: float) -> None:
    """
    Cloth speeds up down a slope more slippery than the engine's own friction by what
    the friction of that slope leaves of gravity.
    """
    slope = numpy.radians(25.0)
    simulator, downhill = simulate_on_slope(
        tmp_path=tmp_path, slope=slope, friction=friction
    )
    engine = simulator.cloth_engine
    gravity = -simulator._mj_model.opt.gravity[2]
    acceleration = gravity * (numpy.sin(slope) - friction * numpy.cos(slope))
    duration = 0.5
    start = engine.positions.mean(axis=0)

    advance(simulator=simulator, seconds=duration)

    distance = (engine.positions.mean(axis=0) - start) @ downhill
    assert distance == pytest.approx(acceleration * duration**2 / 2, rel=0.1)


def test_cloth_presses_on_the_table_with_its_weight(tmp_path: Path) -> None:
    """
    Over time, a heavy mat lying on a table pushes it down as hard as gravity pulls the
    mat.
    """
    cloth = replace(create_sheet(), areal_density=50.0)
    simulator = simulate(
        tmp_path=tmp_path,
        cloths=[cloth],
        table={
            "type": mujoco.mjtGeom.mjGEOM_BOX,
            "size": [0.3, 0.3, 0.02],
            "pos": [0, 0, 0.97],
        },
    )
    engine = simulator.cloth_engine
    duration = 2.0
    engine.resting_time = 2 * duration
    advance(simulator=simulator, seconds=duration / 2)
    step_count = round(duration / 2 / simulator.step_size)
    force = numpy.zeros(3)
    for _ in range(step_count):
        simulator.step()
        force += engine.pressing_force(body_name="world") / step_count

    gravity = simulator._mj_model.opt.gravity[2]
    weight = gravity * cloth.areal_density * 0.3**2
    assert force == pytest.approx([0, 0, weight], abs=0.1 * abs(weight))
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


# %% holding


def test_a_finger_pushes_cloth_only_once_it_has_let_go_and_left(
    tmp_path: Path,
) -> None:
    """
    A finger closing on the corner of a sheet its palm holds does not disturb the sheet,
    neither then nor when it lets go, but pushes it down when it comes back.
    """
    cloth = create_sheet()
    table_top = 0.998
    corner = cloth.vertices[0]
    simulator = simulate(
        tmp_path=tmp_path,
        cloths=[cloth],
        table={
            "type": mujoco.mjtGeom.mjGEOM_BOX,
            "size": [0.1, 0.1, 0.02],
            "pos": [0, 0, table_top - 0.02],
        },
        finger=corner.tolist(),
    )
    engine = simulator.cloth_engine
    data = simulator._mj_data
    joints = [data.joint("palm"), data.joint("finger")]

    def move_hand(*, height: float, sideways: float, seconds: float) -> None:
        """
        :param height: How far above the corner the palm goes.
        :param sideways: How far from the palm, towards the middle of the sheet, the
            finger goes.
        :param seconds: How long it takes.
        """
        start = numpy.array([joint.qpos[0] for joint in joints])
        end = numpy.array([height, sideways])
        step_count = round(seconds / simulator.step_size)
        for step in range(1, step_count + 1):
            position = start + (end - start) * step / step_count
            for joint, value in zip(joints, position):
                joint.qpos[0], joint.qvel[0] = value, 0.0
            simulator.step()

    middle = numpy.linalg.norm(cloth.vertices[:, :2], axis=1).argmin()
    joints[1].qpos[0] = -0.05
    mujoco.mj_forward(simulator._mj_model, data)
    simulator.callbacks["pin_flex_vertices"](
        flex_name=cloth.name, body_name="palm", body_P_centre=[0, 0, 0], radius=0.015
    )
    move_hand(height=0, sideways=0.02, seconds=0.3)
    move_hand(height=0, sideways=0.02, seconds=0.3)
    assert engine.pressing_force(body_name="finger").tolist() == [0, 0, 0]
    assert engine.positions[middle] == pytest.approx(cloth.vertices[middle], abs=5e-3)

    simulator.callbacks["unpin_flex_vertices"](flex_name=cloth.name)
    move_hand(height=0.1, sideways=0.02, seconds=0.3)
    assert engine.positions[middle] == pytest.approx(cloth.vertices[middle], abs=5e-3)

    to_middle = numpy.linalg.norm(corner[:2])
    move_hand(height=0.1, sideways=to_middle, seconds=0.3)
    move_hand(
        height=table_top + 0.02 + engine.contact_distance - corner[2],
        sideways=to_middle,
        seconds=0.3,
    )
    assert engine.pressing_force(body_name="finger")[2] > 0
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


@pytest.mark.parametrize("shear_stiffness", [25.0, 50.0])
def test_hanging_cloth_stretches_under_its_weight(
    tmp_path: Path, shear_stiffness: float
) -> None:
    """
    A heavy sheet held along its upper edge gets longer by half its weight over its
    tensile stiffness, since each part carries only what hangs below it.
    """
    lying = create_sheet(height=0)
    cloth = replace(lying, vertices=lying.vertices[:, [0, 2, 1]], areal_density=2.0)
    simulator = simulate(tmp_path=tmp_path, cloths=[cloth])
    engine = simulator.cloth_engine
    engine.shear_stiffness = shear_stiffness
    engine.reset(model=simulator._mj_model, data=simulator._mj_data)
    height = cloth.vertices[:, 2]
    engine.grip_vertices(
        cloth_name=cloth.name,
        body_name="hook",
        vertices=numpy.flatnonzero(height > 0.1499),
        model=simulator._mj_model,
        data=simulator._mj_data,
    )

    advance(simulator=simulator, seconds=3.0)

    gravity = -simulator._mj_model.opt.gravity[2]
    length = numpy.ptp(height)
    weight_per_width = cloth.areal_density * gravity * length
    sunk = (height - engine.positions[:, 2])[height < -0.1499].mean()
    assert sunk == pytest.approx(
        weight_per_width / 2 / engine.tensile_stiffness * length, rel=0.1
    )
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


def test_waves_in_the_cloth_die_out(tmp_path: Path) -> None:
    """
    Two waves across the sheet slow down at the rate of the diffusivity times their
    squared wave number, while the sheet as a whole keeps its momentum.
    """
    cloth = create_sheet()
    simulator = simulate(tmp_path=tmp_path, cloths=[cloth])
    engine = simulator.cloth_engine
    wave_number = 2 * numpy.pi / 0.15
    wave = numpy.cos(wave_number * (cloth.vertices[:, 0] + 0.15))
    common_velocity = 0.5
    engine._state.velocity = engine._to_tensor(
        numpy.stack([0 * wave, wave + common_velocity, 0 * wave], axis=1)
    )
    masses = engine._model.vertex_mass.double()
    momentum = masses @ engine._state.velocity.double()
    duration = 0.5

    engine._even_out_velocities(duration=duration)

    left = engine._state.velocity[:, 1].cpu().numpy() - common_velocity
    assert (left @ wave) / (wave @ wave) == pytest.approx(
        numpy.exp(-engine.velocity_diffusivity * wave_number**2 * duration), rel=0.1
    )
    assert (masses @ engine._state.velocity.double()).tolist() == pytest.approx(
        momentum.tolist(), abs=1e-6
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
