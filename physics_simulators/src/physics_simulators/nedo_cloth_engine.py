"""
Cloth simulated by NeDO, a solver on the GPU that learned to minimize the energy of
deforming cloth: https://github.com/zhojyu/nedo.

.. note:: Importing this module requires the ``nedo`` package, which nothing else in
    ``physics_simulators`` needs.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field, replace
from pathlib import Path

import mujoco
import numpy
import torch
import trimesh
from nedo.collision import BodyContactQuery
from nedo.config import (
    Material,
    PhysicsConfig,
    SolverConfig,
    inference_weights,
    load_checkpoint,
)
from nedo.model import Model, ModelBuilder
from nedo.nn.network import LearnedOptimizer
from nedo.solver.solver import Solver
from nedo.state import Control, State
from numpy.typing import NDArray
from scipy.spatial import cKDTree

from physics_simulators.cloth_engine import ClothEngine
from physics_simulators.exceptions import (
    ClothPassesThroughItselfError,
    ClothSimulationDivergedError,
    ColliderWithoutSurfaceError,
)

# %% what pushes the cloth


@dataclass(eq=False, kw_only=True)
class SceneColliders:
    """
    The surfaces of geoms that cloth can touch, as triangles.
    """

    geom_ids: NDArray[numpy.int64]
    """
    The id of each geom.
    """

    vertices: NDArray[numpy.float64]
    """
    The vertices of every surface, each in the frame of its geom.
    """

    vertex_owners: NDArray[numpy.int64]
    """
    For each vertex, which of :attr:`geom_ids` it belongs to.
    """

    triangles: NDArray[numpy.int64]
    """
    The indices of each triangle's vertices.
    """

    @classmethod
    def from_geoms(
        cls, *, model: mujoco.MjModel, geom_ids: NDArray[numpy.int64]
    ) -> SceneColliders:
        """
        :param model: The model of the scene.
        :param geom_ids: The ids of the geoms.
        :return: The surfaces of these geoms.
        """
        surfaces = [cls._surface_of(model=model, geom_id=index) for index in geom_ids]
        vertex_counts = [len(surface.vertices) for surface in surfaces]
        first_vertices = numpy.cumsum([0, *vertex_counts])
        return cls(
            geom_ids=geom_ids,
            vertices=numpy.concatenate(
                [numpy.empty((0, 3)), *(surface.vertices for surface in surfaces)]
            ),
            vertex_owners=numpy.repeat(numpy.arange(len(geom_ids)), vertex_counts),
            triangles=numpy.concatenate(
                [
                    numpy.empty((0, 3), dtype=numpy.int64),
                    *(
                        surface.faces + first_vertex
                        for surface, first_vertex in zip(surfaces, first_vertices)
                    ),
                ]
            ),
        )

    @staticmethod
    def geoms_near(
        *,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        positions: NDArray[numpy.float64],
        clearance: float,
    ) -> NDArray[numpy.int64]:
        """
        :param model: The model of the scene.
        :param data: The state the scene is in.
        :param positions: The vertices of the cloth.
        :param clearance: How far from the cloth a geom counts as near, in metres.
        :return: The ids of the colliding geoms whose bounding box reaches the box around
            the cloth, and those of every colliding plane.
        """
        rotations = data.geom_xmat.reshape(-1, 3, 3)
        centres = data.geom_xpos + numpy.einsum(
            "gij,gj->gi", rotations, model.geom_aabb[:, :3]
        )
        extents = numpy.einsum(
            "gij,gj->gi", numpy.abs(rotations), model.geom_aabb[:, 3:]
        )
        near = (
            (centres + extents >= positions.min(axis=0) - clearance)
            & (centres - extents <= positions.max(axis=0) + clearance)
        ).all(axis=1)
        near |= model.geom_type == mujoco.mjtGeom.mjGEOM_PLANE
        near &= (model.geom_contype | model.geom_conaffinity) != 0
        return numpy.flatnonzero(near)

    @staticmethod
    def _surface_of(*, model: mujoco.MjModel, geom_id: int) -> trimesh.Trimesh:
        """
        :param model: The model holding the geom.
        :param geom_id: The id of the geom.
        :return: The surface of the geom in its own frame; that of a mesh is its convex
            hull, which is what MuJoCo collides it as.
        :raises ColliderWithoutSurfaceError: If the geom's type has no such surface.
        """
        size = model.geom_size[geom_id]
        match mujoco.mjtGeom(model.geom_type[geom_id]):
            case mujoco.mjtGeom.mjGEOM_BOX:
                return trimesh.creation.box(extents=2 * size)
            case mujoco.mjtGeom.mjGEOM_SPHERE:
                return trimesh.creation.icosphere(radius=size[0])
            case mujoco.mjtGeom.mjGEOM_ELLIPSOID:
                return trimesh.creation.icosphere().apply_scale(size)
            case mujoco.mjtGeom.mjGEOM_CAPSULE:
                capsule = trimesh.creation.capsule(height=2 * size[1], radius=size[0])
                return capsule.apply_translation(-capsule.bounds.mean(axis=0))
            case mujoco.mjtGeom.mjGEOM_CYLINDER:
                return trimesh.creation.cylinder(radius=size[0], height=2 * size[1])
            case mujoco.mjtGeom.mjGEOM_PLANE:
                return SceneColliders._slab_below_plane(half_extents=size[:2])
            case mujoco.mjtGeom.mjGEOM_MESH:
                mesh = model.mesh(model.geom_dataid[geom_id])
                first_vertex = mesh.vertadr[0]
                return trimesh.convex.convex_hull(
                    model.mesh_vert[first_vertex : first_vertex + mesh.vertnum[0]]
                )
            case unsupported:
                raise ColliderWithoutSurfaceError(
                    geom_id=int(geom_id), geom_type=unsupported.name
                )

    @staticmethod
    def _slab_below_plane(
        *,
        half_extents: NDArray[numpy.float64],
        endless_half_extent: float = 50.0,
        thickness: float = 1.0,
    ) -> trimesh.Trimesh:
        """
        :param half_extents: The plane's half extents, zero where it is endless.
        :param endless_half_extent: The half extent an endless plane gets, in metres.
        :param thickness: How far the slab reaches down, in metres.
        :return: A slab whose top is the plane.
        """
        reach = numpy.where(half_extents > 0, half_extents, endless_half_extent)
        slab = trimesh.creation.box(extents=[*(2 * reach), thickness])
        return slab.apply_translation([0, 0, -thickness / 2])


# %% the engine


@dataclass(eq=False, kw_only=True)
class NedoClothEngine(ClothEngine):
    """
    Simulates cloth with NeDO on an NVIDIA GPU.

    Layers never pass through each other, and several cloths lie on top of each other as one.

    .. warning:: NeDO's authors ask to use its trained weights for research only.

    .. note:: The cloth pulls on the body holding it, but does not push back on what it
        merely touches.
    """

    checkpoint_path: Path
    """
    The trained weights, a file of the ``checkpoints`` folder of NeDO's repository.
    """

    step_size: float = 1 / 300

    iterations: int = 30
    """
    How often NeDO improves its solution of a step.

    A cloth of 2,000 vertices lies still with 10, one of 50,000 needs 20 or more.
    """

    stretch_stiffness: float = 25.0
    """
    How strongly the cloth resists being stretched, in newtons per metre.

    .. note:: Woven cotton reaches about 1000 N/m, which NeDO does not stay stable at.
    """

    area_stiffness: float = 40.0
    """
    How strongly the cloth resists a change of its area, in newtons per metre.
    """

    friction: float = 0.5
    """
    The friction coefficient between cloth and anything it touches, cloth included.
    """

    contact_distance: float = 2e-3
    """
    From which distance on touching surfaces push each other away, in metres.
    """

    contact_stiffness: float = 1000.0
    """
    How strongly they do, in newtons per metre.
    """

    contact_search_distance: float = 0.01
    """
    How far apart parts of the cloth may be to be checked for contact, in metres.

    The cloth moves by less than this in one iteration.
    """

    compiles_device_graph: bool = False
    """
    Whether NeDO compiles its steps into one device graph, which is faster but requires
    a driver of CUDA 12.4 or newer.
    """

    resting_time: float = 0.5
    """
    Over how much time, in seconds, the cloth is checked for being at rest.
    """

    resting_distance: float = 1e-3
    """
    How far cloth at rest may drift in that time, in metres.

    Cloth at rest is left as it lies.
    """

    waking_distance: float = 0.05
    """
    How close to resting cloth something has to move, in metres, to have it simulated
    again.
    """

    collider_distance: float = 0.3
    """
    How close to the cloth a geom has to be, in metres, to be handed to NeDO, which
    slows down with every geom.
    """

    computing_time: float = field(init=False, default=0.0)
    """
    How much real time simulating the cloth has taken, in seconds.
    """

    _network: LearnedOptimizer = field(init=False, repr=False)
    """
    The trained solver.
    """

    _origin: NDArray[numpy.float64] = field(init=False, repr=False)
    """
    The point of the world NeDO computes around, close to the cloth, since it computes
    in single precision.
    """

    _colliders: SceneColliders = field(init=False, repr=False)
    """
    The surfaces that push the cloth.
    """

    _geom_poses: NDArray[numpy.float64] = field(init=False, repr=False)
    """
    Where every geom of the scene was after the last step.
    """

    _collider_vertices: torch.Tensor = field(init=False, repr=False)
    """
    The colliders' vertices in their own frames, on the GPU.
    """

    _collider_vertex_owners: torch.Tensor = field(init=False, repr=False)
    """
    Which collider each of them belongs to, on the GPU.
    """

    _collider_query: BodyContactQuery | None = field(init=False, repr=False)
    """
    NeDO's search for contacts with the colliders, ``None`` without any.
    """

    _model: Model = field(init=False, repr=False)
    """
    NeDO's description of the cloths, held by nothing.
    """

    _solver: Solver = field(init=False, repr=False)
    """
    NeDO's solver of the cloths as they are held now.
    """

    _state: State = field(init=False, repr=False)
    """
    The cloths' state on the GPU.
    """

    _is_at_rest: bool = field(init=False, default=False, repr=False)
    """
    Whether the cloth is left as it lies.
    """

    _observed_positions: NDArray[numpy.float64] = field(init=False, repr=False)
    """
    Where the cloth was when it was last checked for being at rest.
    """

    _observed_step_count: int = field(init=False, default=0, repr=False)
    """
    How many steps it has been simulated since.
    """

    def __post_init__(self) -> None:
        """
        Read the trained solver from :attr:`checkpoint_path`.
        """
        weights = inference_weights(load_checkpoint(self.checkpoint_path))
        network = LearnedOptimizer(**weights["config"]["network"])
        network.load_state_dict(weights["network"])
        self._network = network.to(self.device).eval()

    @property
    def device(self) -> torch.device:
        """
        The GPU everything is computed on.
        """
        return torch.device("cuda")

    @property
    def nedo_R_world(self) -> NDArray[numpy.float64]:
        """
        The rotation from the world, whose z-axis points up, into NeDO's frame, whose
        y-axis does.
        """
        return numpy.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])

    # %% getting ready

    def _prepare(self, *, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        self._separate_layers()
        self._origin = self.positions.mean(axis=0)
        self._geom_poses = self._poses_of_every_geom(data=data)
        self._model = self._describe_cloths()
        self._state = State(
            self._to_nedo_points(self.positions),
            self._to_tensor(self.velocities @ self.nedo_R_world.T),
        )
        self._choose_colliders(model=model, data=data, distance=self.collider_distance)

    def _choose_colliders(
        self, *, model: mujoco.MjModel, data: mujoco.MjData, distance: float
    ) -> None:
        """
        Hand the geoms near the cloth to NeDO.

        :param model: The model of the scene.
        :param data: The state the scene is in.
        :param distance: How close to the cloth they have to be, in metres.
        """
        self._colliders = SceneColliders.from_geoms(
            model=model,
            geom_ids=SceneColliders.geoms_near(
                model=model, data=data, positions=self.positions, clearance=distance
            ),
        )
        self._collider_vertices = self._to_tensor(self._colliders.vertices)
        self._collider_vertex_owners = torch.as_tensor(
            self._colliders.vertex_owners, device=self.device
        )
        self._collider_query = (
            BodyContactQuery(
                torch.as_tensor(self._colliders.triangles, device=self.device)
            )
            if len(self._colliders.triangles)
            else None
        )
        self._apply_grips()

    @staticmethod
    def _poses_of_every_geom(*, data: mujoco.MjData) -> NDArray[numpy.float64]:
        """
        :param data: The state the scene is in.
        :return: Of each geom the rotation, row by row, followed by the position.
        """
        return numpy.hstack([data.geom_xmat, data.geom_xpos])

    def _describe_cloths(self) -> Model:
        """
        :return: NeDO's description of the cloths, held by nothing.
        """
        rest = numpy.concatenate([cloth.vertices for cloth in self.cloths])
        model = ModelBuilder(
            self._to_nedo_points(rest),
            torch.as_tensor(self._triangles, dtype=torch.long, device=self.device),
        ).build(
            Material(
                density=1.0,
                tri_ke=self.stretch_stiffness,
                tri_ka=self.area_stiffness,
                edge_ke=1.0,
                friction=self.friction,
                cloth_friction=self.friction,
            ),
            PhysicsConfig(
                dt=self.step_size,
                body_contact_radius=self.contact_distance,
                cloth_contact_radius=self.contact_distance,
                body_contact_stiffness=self.contact_stiffness,
                cloth_contact_stiffness=self.contact_stiffness,
            ),
        )
        return self._with_material_of_each_cloth(model=model)

    def _with_material_of_each_cloth(self, *, model: Model) -> Model:
        """
        :param model: A description of the cloths with unit density and bending
            stiffness.
        :return: The same description with the density and the bending rigidity of each
            :class:`ClothMesh`.

        .. note:: NeDO's own stiffness of an edge would let the same cloth bend more
            easily the finer its mesh is. Relating it to the areas beside the edge makes
            a sheet take half its rigidity times its squared curvature per area.
        """
        density = torch.empty_like(model.vertex_mass)
        rigidity = torch.empty_like(model.vertex_mass)
        for cloth in self.cloths:
            vertices = self.vertices_of(cloth_name=cloth.name)
            density[vertices] = cloth.areal_density
            rigidity[vertices] = cloth.bending_rigidity
        # a hinge lists the two vertices opposite of its edge, then those of the edge
        hinges = model.rest[model.bending_indices]
        edges = hinges[:, 3] - hinges[:, 2]
        areas = sum(
            torch.linalg.cross(edges, hinges[:, side] - hinges[:, 2]).norm(dim=-1) / 2
            for side in range(2)
        )
        return replace(
            model,
            vertex_mass=model.vertex_mass * density,
            bending_weight=rigidity[model.bending_indices[:, 2]]
            * edges.square().sum(dim=-1)
            / areas,
        )

    @property
    def _triangles(self) -> NDArray[numpy.int64]:
        """
        The indices of the vertices of every cloth's triangles.
        """
        return numpy.concatenate(
            [
                cloth.triangles + self.vertices_of(cloth_name=cloth.name).start
                for cloth in self.cloths
            ]
        )

    def _separate_layers(self, *, round_count: int = 100) -> None:
        """
        Move vertices of :attr:`positions` towards their neighbours where the cloths
        pass through themselves or each other, until they no longer do. NeDO would keep
        such layers apart on the wrong side and tear the cloth.

        :param round_count: How often to try.
        :raises ClothPassesThroughItselfError: If they still do after that.
        """
        surface = trimesh.Trimesh(self.positions, self._triangles, process=False)
        for _ in range(round_count):
            crossing_vertices = self._find_crossing_vertices(surface=surface)
            if len(crossing_vertices) == 0:
                self.positions = numpy.array(surface.vertices)
                return
            surface.vertices[crossing_vertices] = [
                (
                    surface.vertices[vertex]
                    + surface.vertices[surface.vertex_neighbors[vertex]].mean(axis=0)
                )
                / 2
                for vertex in crossing_vertices
            ]
        raise ClothPassesThroughItselfError(
            cloth_names=[cloth.name for cloth in self.cloths],
            crossing_vertex_count=len(crossing_vertices),
        )

    @staticmethod
    def _find_crossing_vertices(*, surface: trimesh.Trimesh) -> NDArray[numpy.int64]:
        """
        :param surface: The surface of the cloths.
        :return: The indices of the vertices of every edge that passes through a triangle
            it shares no vertex with, and of those triangles.
        """
        positions, triangles = numpy.asarray(surface.vertices), surface.faces
        edges = surface.edges_unique
        starts, ends = positions[edges[:, 0]], positions[edges[:, 1]]
        corners = positions[triangles]
        centroids = corners.mean(axis=1)
        reach = (
            numpy.linalg.norm(corners - centroids[:, None], axis=2).max()
            + numpy.linalg.norm(ends - starts, axis=1).max() / 2
        )
        neighbours = cKDTree((starts + ends) / 2).sparse_distance_matrix(
            cKDTree(centroids), reach, output_type="ndarray"
        )
        edge, triangle = neighbours["i"], neighbours["j"]
        apart = (triangles[triangle][:, :, None] != edges[edge][:, None, :]).all(
            axis=(1, 2)
        )
        edge, triangle = edge[apart], triangle[apart]
        # Möller-Trumbore: where along the edge, and where in the triangle, they meet
        direction = ends[edge] - starts[edge]
        first_side = corners[triangle, 1] - corners[triangle, 0]
        second_side = corners[triangle, 2] - corners[triangle, 0]
        normal = numpy.cross(direction, second_side)
        determinant = (first_side * normal).sum(axis=1)
        is_crossing = determinant != 0
        determinant = numpy.where(is_crossing, determinant, 1.0)
        offset = starts[edge] - corners[triangle, 0]
        cross = numpy.cross(offset, first_side)
        first_weight = (offset * normal).sum(axis=1) / determinant
        second_weight = (direction * cross).sum(axis=1) / determinant
        along = (second_side * cross).sum(axis=1) / determinant
        is_crossing &= (first_weight >= 0) & (second_weight >= 0)
        is_crossing &= (first_weight + second_weight <= 1) & (along >= 0) & (along <= 1)
        return numpy.unique(
            numpy.concatenate(
                [
                    edges[edge[is_crossing]].ravel(),
                    triangles[triangle[is_crossing]].ravel(),
                ]
            )
        )

    def _apply_grips(self) -> None:
        held = torch.zeros(len(self.positions), dtype=torch.bool, device=self.device)
        held[torch.as_tensor(self._held_vertices, device=self.device)] = True
        self._solver = Solver(
            replace(self._model, pinned=held),
            self._network,
            torch.empty((0, 3), dtype=torch.long, device=self.device),
            body_query=self._collider_query,
            pin_indices=torch.as_tensor(self._held_vertices, device=self.device),
            config=SolverConfig(
                iterations=self.iterations,
                dat=True,
                query_radius=self.contact_search_distance,
                reuse_contacts=True,
                collision_backend="counting",
                cuda_graph=self.compiles_device_graph,
            ),
        )
        self._state = State(self._state.positions, self._state.velocity)
        self._start_observing()

    @property
    def _held_vertices(self) -> NDArray[numpy.int64]:
        """
        The indices of the vertices any body holds, in the order of :attr:`grips`.
        """
        return numpy.concatenate(
            [numpy.empty(0, dtype=numpy.int64), *(grip.vertices for grip in self.grips)]
        )

    # %% simulating

    def _simulate(
        self, *, model: mujoco.MjModel, data: mujoco.MjData, step_count: int
    ) -> None:
        previous_poses, self._geom_poses = (
            self._geom_poses,
            self._poses_of_every_geom(data=data),
        )
        if self._is_at_rest and not self._is_disturbed(
            previous_poses=previous_poses, model=model, data=data
        ):
            return
        self._is_at_rest = False
        start = time.perf_counter()
        approaching = SceneColliders.geoms_near(
            model=model,
            data=data,
            positions=self.positions,
            clearance=self.waking_distance,
        )
        if not numpy.isin(approaching, self._colliders.geom_ids).all():
            self._choose_colliders(
                model=model, data=data, distance=self.collider_distance
            )
        self._solver.step_many(
            self._state,
            self._controls(
                previous_poses=previous_poses,
                held_points=self._held_points(model=model, data=data),
                step_count=step_count,
            ),
        )
        self._read_state(step_count=step_count)
        self.computing_time += time.perf_counter() - start

    def _is_disturbed(
        self,
        *,
        previous_poses: NDArray[numpy.float64],
        model: mujoco.MjModel,
        data: mujoco.MjData,
        smallest_motion: float = 1e-6,
    ) -> bool:
        """
        :param previous_poses: Where every geom was.
        :param model: The model of the scene.
        :param data: The state the scene is in.
        :param smallest_motion: From which change of its pose on a geom has moved.
        :return: Whether a geom close to the cloth moved.
        """
        near = SceneColliders.geoms_near(
            model=model,
            data=data,
            positions=self.positions,
            clearance=self.waking_distance,
        )
        motions = numpy.abs(self._geom_poses[near] - previous_poses[near])
        return bool((motions > smallest_motion).any())

    def _held_points(
        self, *, model: mujoco.MjModel, data: mujoco.MjData
    ) -> NDArray[numpy.float64]:
        """
        :param model: The model holding the bodies.
        :param data: The state they are in.
        :return: Where the held vertices belong, in the order of :attr:`grips`.
        """
        return numpy.concatenate(
            [
                numpy.empty((0, 3)),
                *(grip.world_P_vertices(model=model, data=data) for grip in self.grips),
            ]
        )

    def _controls(
        self,
        *,
        previous_poses: NDArray[numpy.float64],
        held_points: NDArray[numpy.float64],
        step_count: int,
    ) -> list[Control]:
        """
        :param previous_poses: Where every geom was after the last step.
        :param held_points: Where the held vertices belong after these steps.
        :param step_count: How many steps to take.
        :return: What moves the cloth in each of the steps, going from where it was to
            where it is now in equal parts.
        """
        shares = numpy.linspace(0, 1, step_count + 1)
        geom_ids = self._colliders.geom_ids
        surfaces = [
            self._place_colliders(
                poses=(1 - share) * previous_poses[geom_ids]
                + share * self._geom_poses[geom_ids]
            )
            for share in shares
        ]
        previous_points = self.positions[self._held_vertices]
        return [
            Control(
                body_current=surfaces[step],
                body_next=surfaces[step + 1],
                pin_targets=self._to_nedo_points(
                    (1 - shares[step + 1]) * previous_points
                    + shares[step + 1] * held_points
                ),
            )
            for step in range(step_count)
        ]

    def _place_colliders(self, *, poses: NDArray[numpy.float64]) -> torch.Tensor:
        """
        :param poses: The pose of each collider, see :meth:`_poses_of_every_geom`.
        :return: Where NeDO finds the vertices of the colliders.
        """
        rotations = self._to_tensor(self.nedo_R_world @ poses[:, :9].reshape(-1, 3, 3))
        translations = self._to_nedo_points(poses[:, 9:])
        owners = self._collider_vertex_owners
        return (
            torch.einsum("vij,vj->vi", rotations[owners], self._collider_vertices)
            + translations[owners]
        )

    def _read_state(self, *, step_count: int) -> None:
        """
        Copy the cloth from the GPU.

        :param step_count: How many steps were taken since the last copy.
        :raises ClothSimulationDivergedError: If the positions are not finite.
        """
        self.positions = (
            self._state.positions.double().cpu().numpy() @ self.nedo_R_world
            + self._origin
        )
        self.velocities = (
            self._state.velocity.double().cpu().numpy() @ self.nedo_R_world
        )
        if not numpy.isfinite(self.positions).all():
            raise ClothSimulationDivergedError(simulated_time=self.simulated_time)
        self._observed_step_count += step_count
        if self._observed_step_count * self.step_size < self.resting_time:
            return
        drifts = numpy.linalg.norm(self.positions - self._observed_positions, axis=1)
        self._start_observing()
        # a few vertices trembling in a crease do not keep the cloth awake
        self._is_at_rest = (
            numpy.percentile(drifts, 99) < self.resting_distance and not self.grips
        )

    def _start_observing(self) -> None:
        """
        Start another check for the cloth being at rest.
        """
        self._is_at_rest = False
        self._observed_positions = self.positions
        self._observed_step_count = 0

    def _compute_grip_forces(self) -> NDArray[numpy.float64]:
        positions = self._state.positions
        # without motion between these positions, what remains is weight and elasticity
        gradient = self._solver.energy.gradient(
            positions, positions, positions, cloth_pairs=None
        )
        held = torch.as_tensor(self._held_vertices, device=self.device)
        return -gradient[held].double().cpu().numpy() @ self.nedo_R_world

    # %% between the world and NeDO

    def _to_tensor(self, values: NDArray[numpy.float64]) -> torch.Tensor:
        """
        :param values: Any numbers.
        :return: The same on the GPU, in NeDO's precision.
        """
        return torch.as_tensor(
            numpy.ascontiguousarray(values), dtype=torch.float32, device=self.device
        )

    def _to_nedo_points(self, points: NDArray[numpy.float64]) -> torch.Tensor:
        """
        :param points: Points in the world.
        :return: The same points where NeDO computes with them.
        """
        return self._to_tensor((points - self._origin) @ self.nedo_R_world.T)
