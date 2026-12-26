"""
Engines that simulate the cloth of a MuJoCo scene in place of MuJoCo.

MuJoCo keeps simulating everything rigid. A cloth engine reads from it where the geoms
are, moves the cloth accordingly, and hands back where the cloth is to be drawn.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field

import mujoco
import numpy
from numpy.typing import NDArray

from physics_simulators.exceptions import ClothNotFoundError

# %% what is simulated


@dataclass(eq=False, kw_only=True)
class ClothMesh:
    """
    A sheet of cloth triangles, unstressed as it lies when the simulation starts.
    """

    name: str
    """
    The name of the flex the cloth is drawn as.
    """

    vertices: NDArray[numpy.float64]
    """
    Where the n vertices start in the world, of shape (n, 3), in metres.
    """

    triangles: NDArray[numpy.int64]
    """
    The indices of each triangle's vertices, of shape (m, 3).
    """

    areal_density: float
    """
    Mass per area, in kilograms per square metre.
    """

    bending_rigidity: float
    """
    How strongly the cloth resists being bent, in newton metres.
    """


@dataclass(eq=False, kw_only=True)
class ClothGrip:
    """
    Vertices a body holds, so that they move along with it.
    """

    cloth_name: str
    """
    The cloth being held.
    """

    body_name: str
    """
    The body holding it.
    """

    vertices: NDArray[numpy.int64]
    """
    The indices of the held vertices among the vertices of every cloth.
    """

    body_P_vertices: NDArray[numpy.float64]
    """
    Where the body holds each of them, in the body's frame.
    """

    def world_P_vertices(
        self, *, model: mujoco.MjModel, data: mujoco.MjData
    ) -> NDArray[numpy.float64]:
        """
        :param model: The model holding the body.
        :param data: The state the body is in.
        :return: Where the held vertices belong now, in the world.
        """
        body = data.body(model.body(self.body_name).id)
        return self.body_P_vertices @ body.xmat.reshape(3, 3).T + body.xpos


@dataclass(eq=False, kw_only=True)
class ClothState:
    """
    One moment of every cloth of an engine, from which :meth:`ClothEngine.restore_state`
    lets the cloth continue.
    """

    simulated_time: float
    """
    The moment, in seconds of simulated time.
    """

    positions: NDArray[numpy.float64]
    """
    Where every vertex is, in the world.
    """

    velocities: NDArray[numpy.float64]
    """
    How fast every vertex moves, in metres per second.
    """

    grips: list[ClothGrip]
    """
    What is held.
    """


# %% engines


@dataclass(eq=False, kw_only=True)
class ClothEngine(ABC):
    """
    Simulates the cloths of a MuJoCo scene, pushed and held by the scene's bodies.

    .. note:: The external force MuJoCo applies to a body, ``xfrc_applied``, belongs to
        the engine while that body holds cloth.
    """

    step_size: float
    """
    How much simulated time one step of the engine covers, in seconds; MuJoCo's own step
    size is independent of it.
    """

    cloths: list[ClothMesh] = field(init=False, default_factory=list)
    """
    The cloths the engine simulates, one after another in :attr:`positions`.
    """

    positions: NDArray[numpy.float64] = field(init=False, repr=False)
    """
    Where every vertex of every cloth is in the world.
    """

    velocities: NDArray[numpy.float64] = field(init=False, repr=False)
    """
    How fast every vertex of every cloth moves, in metres per second.
    """

    simulated_time: float = field(init=False, default=0.0)
    """
    How far the cloth has been simulated, in seconds.
    """

    grips: list[ClothGrip] = field(init=False, default_factory=list)
    """
    What bodies hold of the cloths.
    """

    _prepared_model: mujoco.MjModel | None = field(init=False, repr=False, default=None)
    """
    The model the engine last got ready for; a scene that changes gets a new one.
    """

    def load(
        self,
        *,
        cloths: list[ClothMesh],
        model: mujoco.MjModel,
        data: mujoco.MjData,
    ) -> None:
        """
        Take over the cloths of a scene, lying where their meshes lie.

        :param cloths: The cloths to simulate.
        :param model: The model whose geoms push the cloths, which holds a flex of the
            name of each cloth.
        :param data: The state the model is in.
        """
        self.cloths = cloths
        self.reset(model=model, data=data)

    def reset(self, *, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        """
        Lay every cloth back to where it started, held by nothing.

        :param model: The model whose geoms push the cloths.
        :param data: The state the model is in after its own reset.
        """
        positions = numpy.concatenate([cloth.vertices for cloth in self.cloths])
        self.restore_state(
            state=ClothState(
                simulated_time=data.time,
                positions=positions,
                velocities=numpy.zeros_like(positions),
                grips=[],
            ),
            model=model,
            data=data,
        )

    def advance(self, *, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        """
        Simulate the cloth up to the time of ``data``, as far as whole steps of
        :attr:`step_size` reach, and show it there.

        :param model: The model whose geoms push the cloths.
        :param data: The state the geoms have reached.
        """
        if model is not self._prepared_model:
            self._prepare_for(model=model, data=data)
        step_count = int((data.time - self.simulated_time) / self.step_size + 1e-6)
        if step_count == 0:
            return
        self._simulate(model=model, data=data, step_count=step_count)
        self.simulated_time += step_count * self.step_size
        self._pull_on_holders(model=model, data=data)
        self.show_cloth(model=model, data=data)

    def show_cloth(self, *, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        """
        Move the flexes MuJoCo draws the cloths as to where the cloths are.

        :param model: The model holding the flexes.
        :param data: The state they are drawn from.
        """
        for cloth in self.cloths:
            flex_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_FLEX, cloth.name)
            first_vertex = model.flex_vertadr[flex_id]
            vertices = slice(first_vertex, first_vertex + len(cloth.vertices))
            positions = self.positions[self.vertices_of(cloth_name=cloth.name)]
            model.flex_vert[vertices] = positions
            data.flexvert_xpos[vertices] = positions

    def vertices_of(self, *, cloth_name: str) -> slice:
        """
        :param cloth_name: The name of a cloth.
        :return: Where its vertices lie in :attr:`positions`.
        :raises ClothNotFoundError: If the engine simulates no such cloth.
        """
        first_vertex = 0
        for cloth in self.cloths:
            if cloth.name == cloth_name:
                return slice(first_vertex, first_vertex + len(cloth.vertices))
            first_vertex += len(cloth.vertices)
        raise ClothNotFoundError(
            cloth_name=cloth_name,
            known_cloth_names=[cloth.name for cloth in self.cloths],
        )

    def grip_vertices(
        self,
        *,
        cloth_name: str,
        body_name: str,
        vertices: NDArray[numpy.int64],
        model: mujoco.MjModel,
        data: mujoco.MjData,
    ) -> None:
        """
        Let a body hold vertices where they are relative to it, until
        :meth:`release_cloth`.

        :param cloth_name: The name of the cloth.
        :param body_name: The name of the body.
        :param vertices: The indices of the vertices within the cloth.
        :param model: The model holding the body.
        :param data: The state the body is in.
        """
        held = vertices + self.vertices_of(cloth_name=cloth_name).start
        body = data.body(model.body(body_name).id)
        self.grips.append(
            ClothGrip(
                cloth_name=cloth_name,
                body_name=body_name,
                vertices=held,
                body_P_vertices=(self.positions[held] - body.xpos)
                @ body.xmat.reshape(3, 3),
            )
        )
        self._apply_grips()

    def release_cloth(
        self, *, cloth_name: str, model: mujoco.MjModel, data: mujoco.MjData
    ) -> None:
        """
        Let go of every vertex of a cloth.

        :param cloth_name: The name of the cloth.
        :param model: The model holding the bodies that held it.
        :param data: The state they are in.
        :raises ClothNotFoundError: If the engine simulates no such cloth.
        """
        self.vertices_of(cloth_name=cloth_name)
        for grip in self.grips:
            data.xfrc_applied[model.body(grip.body_name).id] = 0.0
        self.grips = [grip for grip in self.grips if grip.cloth_name != cloth_name]
        self._apply_grips()

    def _pull_on_holders(self, *, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        """
        Let the cloth pull on the bodies holding it.

        :param model: The model holding the bodies.
        :param data: The state they are in.
        """
        if not self.grips:
            return
        body_ids = [model.body(grip.body_name).id for grip in self.grips]
        data.xfrc_applied[body_ids] = 0.0
        grip_ends = numpy.cumsum([len(grip.vertices) for grip in self.grips])
        forces_of_grips = numpy.split(self._compute_grip_forces(), grip_ends[:-1])
        for grip, body_id, forces in zip(self.grips, body_ids, forces_of_grips):
            levers = self.positions[grip.vertices] - data.xipos[body_id]
            data.xfrc_applied[body_id, :3] += forces.sum(axis=0)
            data.xfrc_applied[body_id, 3:] += numpy.cross(levers, forces).sum(axis=0)

    def capture_state(self) -> ClothState:
        """
        :return: The current moment of every cloth, for :meth:`restore_state`.
        """
        return ClothState(
            simulated_time=self.simulated_time,
            positions=self.positions.copy(),
            velocities=self.velocities.copy(),
            grips=list(self.grips),
        )

    def restore_state(
        self, *, state: ClothState, model: mujoco.MjModel, data: mujoco.MjData
    ) -> None:
        """
        Put every cloth back to a moment captured by :meth:`capture_state`.

        :param state: The moment.
        :param model: The model whose geoms push the cloths.
        :param data: The state the model was in at that moment.
        """
        self.simulated_time = state.simulated_time
        self.positions = state.positions.copy()
        self.velocities = state.velocities.copy()
        self.grips = list(state.grips)
        self._prepare_for(model=model, data=data)

    def _prepare_for(self, *, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        """
        Get ready for a model the engine has not simulated with, or not from this
        moment, and show the cloth in it.

        :param model: The model whose geoms push the cloths.
        :param data: The state the model is in.
        """
        self._prepared_model = model
        self._prepare(model=model, data=data)
        self.show_cloth(model=model, data=data)

    @abstractmethod
    def _prepare(self, *, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        """
        Get ready to simulate :attr:`cloths` on from :attr:`positions` and
        :attr:`velocities`, held by :attr:`grips`.

        :param model: The model whose geoms push the cloths.
        :param data: The state the model is in.
        """

    @abstractmethod
    def _apply_grips(self) -> None:
        """
        Take note that :attr:`grips` changed.
        """

    @abstractmethod
    def _simulate(
        self, *, model: mujoco.MjModel, data: mujoco.MjData, step_count: int
    ) -> None:
        """
        Move :attr:`positions` and :attr:`velocities` on by a number of steps.

        :param model: The model whose geoms push the cloths.
        :param data: The state the geoms reach by the last of the steps.
        :param step_count: How many steps of :attr:`step_size` to simulate.
        """

    @abstractmethod
    def _compute_grip_forces(self) -> NDArray[numpy.float64]:
        """
        :return: The force the cloth pulls with at each held vertex, in the order of
            :attr:`grips`, in newtons.
        """
