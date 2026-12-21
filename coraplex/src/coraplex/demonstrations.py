"""
Scaffolding shared by real-world robot demonstrations.

A demonstration acquires a world holding its robot and its scene, and performs one plan
against it. The parts that do not vary between demonstrations -- ROS session ownership,
fetching the world from a running controller, merging the scene into it and wrapping
execution in the right environment -- live here, so a demonstration only writes its own
scene and plan.
"""

from __future__ import annotations

import threading
from abc import ABC, abstractmethod
from contextlib import AbstractContextManager, nullcontext
from dataclasses import dataclass, field
from datetime import timedelta
from functools import partial

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from typing_extensions import Callable

from coraplex.exceptions import PerceptionWithoutPhysicalSimulation
from coraplex.perception import CameraFrameCapture
from coraplex.plans.executors import (
    KinematicallySimulatedPlanExecutor,
    PhysicallySimulatedPlanExecutor,
    PlanExecutor,
    SimulatedPlanExecutor,
)
from coraplex.plans.plan_transformation import PlanTransformation
from cramph.visualization import RvizVisualization, WorldVisualization
from cramph.context import ContextExtension, StatechartContext
from cramph.executor import SimulationPacer
from cramph.statechart import Statechart
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.adapters.multi_sim import MujocoSim, SimulatedPerception
from semantic_digital_twin.adapters.ros.world_fetcher import (
    fetch_world_from_service,
    join_shared_world,
)
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.semantic_annotations.semantic_annotations import Floor
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import (
    ActiveConnection,
    FixedConnection,
)

# %% ros session

WORLD_FETCH_TIMEOUT_SECONDS = 300
"""
How long to wait for a controller to serve its world.

Matches giskardpy's own client (``giskardpy/middleware/ros2/giskard_client_executor.py``), which
waits this long for the same race: the world-fetcher server is still parsing the URDF and
starting up when a shorter budget would expire.
"""

SPIN_THREAD_JOIN_TIMEOUT_SECONDS = 5.0
"""
How long to wait for the executor's spin thread to exit after :meth:`Executor.shutdown`.

A daemon thread still running rclpy's native code when the interpreter starts finalizing
gets torn down mid-call, which crashes the process rather than raising a catchable
exception. Joining it here ensures it has actually left that code first.
"""


@dataclass(kw_only=True)
class RobotDemonstrationRosSession:
    """
    A ROS node whose executor is spun on a background thread.

    ..note:: Service responses are delivered by the executor, so a node that is not spun
        blocks every call until its timeout.
    """

    node: Node
    """
    The node that service calls and synchronizers are attached to.
    """

    executor: MultiThreadedExecutor
    """
    Executor delivering this node's callbacks, those of different callback groups at the
    same time.
    """

    owns_context: bool
    """
    Whether this session initialized rclpy and must therefore shut it down again.
    """

    spin_thread: threading.Thread = field(init=False)
    """
    Thread running :attr:`executor`'s spin loop, joined again in :meth:`stop`.
    """

    @classmethod
    def start(cls, *, node_name: str) -> RobotDemonstrationRosSession:
        """
        Create a node and spin its executor, initializing rclpy if nothing else has.

        :param node_name: Name to register the node under.
        """
        owns_context = not rclpy.ok()
        if owns_context:
            rclpy.init()
        node = rclpy.create_node(node_name)
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        session = cls(node=node, executor=executor, owns_context=owns_context)
        session.spin_thread = threading.Thread(
            target=executor.spin, daemon=True, name=f"{node_name}-executor"
        )
        session.spin_thread.start()
        return session

    def fetch_world(
        self, *, timeout_seconds: float = WORLD_FETCH_TIMEOUT_SECONDS
    ) -> World:
        """
        Fetch the world that a controller is serving.

        :param timeout_seconds: How long to wait for the service to answer.
        """
        return fetch_world_from_service(node=self.node, timeout_seconds=timeout_seconds)

    def stop(self) -> None:
        """
        Destroy the node, and release the ROS context if this session created it.
        """
        self.executor.shutdown()
        self.spin_thread.join(timeout=SPIN_THREAD_JOIN_TIMEOUT_SECONDS)
        self.node.destroy_node()
        if self.owns_context and rclpy.ok():
            rclpy.shutdown()

    def __enter__(self) -> RobotDemonstrationRosSession:
        return self

    def __exit__(self, exception_type, exception, traceback) -> None:
        self.stop()


# %% demonstrations


@dataclass(kw_only=True)
class RobotDemonstration(ABC):
    """
    A robot demonstration that performs its plan in the scene of :meth:`build_scene`,
    either against a real controller, whose world the scene is merged into, or in
    simulation, where the robot is put into the scene.

    A physically simulated run performs the plan in the physics of
    :meth:`build_simulation`.
    """

    used_robot: type[AbstractRobot]
    """
    The robot this demonstration uses.
    """

    ros_node_name: str = "robot_demonstration"
    """
    Name of the node a real run registers.
    """

    executor_type: type[PlanExecutor] = KinematicallySimulatedPlanExecutor
    """
    The executor running the plan, which decides whether it drives the real robot or a
    simulated one.
    """

    collision_avoidance: bool = False
    """
    Whether collision avoidance is added to every motion state chart of this run.
    """

    plan_adaptations: list[PlanTransformation] | None = None
    """
    The plan transformations adapting the plan to how the executor runs it in this
    run; ``None`` keeps the defaults of :attr:`executor_type`.
    """

    real_time_factor: float | None = None
    """
    How much faster than real time a kinematically simulated run is ticked; ``None``
    ticks it as fast as the computer allows. Any other run keeps the pace of its
    executor.
    """

    event_segmentation: bool = True
    """
    Whether the events of this run are segmented while the plan is performed, as
    :meth:`segment_events` describes.
    """

    debug: bool = False
    """
    Whether the plan runs in debug mode, publishing every copy of the world a candidate
    is tried in.
    """

    repetitions: int = 1
    """
    How often the plan is performed against the scene.

    Repeating only makes sense for a plan that leaves the scene as it found it, such as
    one carrying an object away and back again.
    """

    scene_joints_movable: bool = True
    """
    Whether the joints of the scene, such as the hinges of its doors and the slides of
    its drawers, can move.

    If not, :meth:`build_scene` replaces each of them with a fixed connection holding it
    where the scene was built with it.
    """

    simulation_time_per_action: timedelta | None = None
    """
    The simulated time every action a simulated run starts adds to the time it may take;
    ``None`` keeps the budget of the executor.
    """

    headless: bool = False
    """
    Whether the physics of a physically simulated run steps without a viewer.
    """

    settling_duration: timedelta = timedelta(seconds=1)
    """
    How long the physics of a physically simulated run steps before the plan starts, for
    the scene to come to rest.
    """

    map_T_scene: HomogeneousTransformationMatrix3Dimensional = field(
        default_factory=HomogeneousTransformationMatrix3Dimensional
    )
    """
    Where the root of the scene lies in the map frame the real robot localizes in.
    """

    visualization: WorldVisualization | None = None
    """
    Shows every simulated run of this demonstration.

    Left ``None``, a simulated run is shown in RViz through :attr:`ros_node`, if there
    is one; a real run is never shown.
    """

    simulated_perception: SimulatedPerception | None = None
    """
    The perception of the robot in a physically simulated run, which the plan can query;
    ``None`` for a run that perceives nothing in simulation.
    """

    ros_session: RobotDemonstrationRosSession | None = field(init=False, default=None)
    """
    Session held for the duration of a real run, and ``None`` in simulation.
    """

    simulation: MujocoSim | None = field(init=False, default=None)
    """
    The physics a physically simulated run performs its plan in while it runs, and
    ``None`` otherwise.
    """

    @abstractmethod
    def scene_specification(self) -> WorldSpecification:
        """
        :return: The map this demonstration acts in, without any robot, see
            :meth:`build_scene`.
        """

    @abstractmethod
    def robot_specification(self) -> RobotSpecification:
        """
        How a simulated run puts :attr:`used_robot` into the scene.

        A real run takes the robot from the controller instead.

        :return: The robot to put into the scene, with where it starts and how fast its
            drive is.
        """

    @abstractmethod
    def is_scene_populated(self, *, world: World) -> bool:
        """
        Whether ``world`` already holds the scene, for instance because the controller
        serving it was given the scene by an earlier run, in which case a real run does
        not merge it in a second time.

        :param world: The world the controller serves.
        :return: Whether ``world`` holds the scene already.
        """

    def populate_scene(self, *, world: World) -> None:
        """
        Add what the plan needs to the freshly built map in ``world``, such as the
        objects it acts on and the semantic annotations of the furniture, see
        :meth:`build_scene`.

        Adds nothing unless a demonstration says what it needs.

        :param world: The scene, which holds no robot yet.
        """

    @abstractmethod
    def build_context_extensions(self, *, world: World) -> list[ContextExtension]:
        """
        Build what the plan's nodes read from their context, at least the
        :class:`~coraplex.plans.context_extensions.RobotAccess` of the robot resolved in
        ``world``, and the :class:`~coraplex.plans.plan_transformation.PlanRewriting` if
        the plan is to be rewritten.
        """

    @abstractmethod
    def build_statechart(self, *, context: StatechartContext) -> Statechart:
        """
        Build the statechart this demonstration performs, in `context`.
        """

    def segment_events(self, *, world: World) -> AbstractContextManager:
        """
        Segment what happens in ``world`` into events while the plan is performed.

        Segments nothing unless a demonstration says what it wants detected.

        :param world: The world the plan is performed in.
        :return: A context manager that segments the events while it is entered.
        """
        return nullcontext()

    @property
    def ros_node(self) -> Node | None:
        """
        The node a real run drives the controller through.
        """
        if self.ros_session is None:
            return None
        return self.ros_session.node

    def build_scene(self) -> World:
        """
        Build the scene: the map of :meth:`scene_specification`, populated by
        :meth:`populate_scene`, with its joints replaced by
        :meth:`replace_joints_with_fixed_connections` unless
        :attr:`scene_joints_movable`, and every floor given its supporting surface.

        :return: A world holding the scene and no robot.
        """
        scene = self.scene_specification().create_world()
        self.populate_scene(world=scene)
        if not self.scene_joints_movable:
            self.replace_joints_with_fixed_connections(world=scene)
        # Without this the first drive over a floor adds its surface to the world. The
        # simulation then reloads and Giskard stops the real robot.
        with scene.modify_world():
            for floor in scene.get_semantic_annotations_by_type(
                semantic_annotation_type=Floor
            ):
                if floor.supporting_surface is None:
                    floor.calculate_supporting_surface()
        return scene

    def replace_joints_with_fixed_connections(self, *, world: World) -> None:
        """
        Replace every joint of ``world``, every connection with a degree of freedom that
        can be actuated, with a fixed connection of the same name that holds its child
        where it currently is. Bodies attached by a free connection stay free.

        :param world: The world whose joints are replaced.
        """
        joints = world.get_connections_by_type(connection_type=ActiveConnection)
        fixed_connections = [
            FixedConnection(
                name=joint.name,
                parent=joint.parent,
                child=joint.child,
                parent_T_connection_expression=joint.origin,
            )
            for joint in joints
        ]
        with world.modify_world():
            for joint in joints:
                world.remove_connection(connection=joint)
            for fixed_connection in fixed_connections:
                world.add_connection(connection=fixed_connection)

    def build_simulated_world(self) -> World:
        """
        Build the world for a simulated run, without contacting a controller: the scene,
        with the robot of :meth:`robot_specification` put into it.

        :return: A world holding the scene and the robot.
        """
        world = self.build_scene()
        self.robot_specification().spawn(world=world)
        return world

    def fetch_real_world(self) -> World:
        """
        Fetch the world the controller serves and keep it synchronized with it, and
        merge the scene into it unless :meth:`is_scene_populated` finds it there
        already.

        The scene's root is fixed at :attr:`map_T_scene` to the root of the fetched
        world, which is the map frame the robot localizes in.

        :return: The world the controller serves, holding the scene.
        """
        world = join_shared_world(
            self.ros_session.node, timeout_seconds=WORLD_FETCH_TIMEOUT_SECONDS
        )
        if not self.is_scene_populated(world=world):
            scene = self.build_scene()
            world.merge_world(
                other=scene,
                root_connection=FixedConnection(
                    parent=world.root,
                    child=scene.root,
                    parent_T_connection_expression=self.map_T_scene,
                ),
            )
        return world

    def acquire_world(self) -> World:
        """
        Obtain the world to act on: built by :meth:`build_simulated_world` for a
        simulated run, and by :meth:`fetch_real_world` otherwise.

        :return: The world the plan is performed in.
        """
        self.ros_session = RobotDemonstrationRosSession.start(
            node_name=self.ros_node_name
        )
        if issubclass(self.executor_type, SimulatedPlanExecutor):
            if self.visualization is None and self.ros_node is not None:
                self.visualization = RvizVisualization(
                    ros_node=self.ros_node, collision_visualization=True
                )
            return self.build_simulated_world()
        return self.fetch_real_world()

    def build_simulation(self, *, world: World) -> MujocoSim:
        """
        :param world: The world the plan is performed in.
        :return: The physics of a physically simulated run, not started yet.
        """
        return MujocoSim(world=world, headless=self.headless)

    def start_simulation(self, *, world: World) -> None:
        """
        Start the physics of a run of a
        :class:`~coraplex.plans.executors.PhysicallySimulatedPlanExecutor` with the
        cameras of :attr:`simulated_perception` mounted, let it step for
        :attr:`settling_duration`, then start :attr:`simulated_perception`. Starts
        nothing for any other run.

        :param world: The world the plan is performed in.
        :raises PerceptionWithoutPhysicalSimulation: If :attr:`simulated_perception` is
            set for a run without physics.
        """
        physically_simulated = issubclass(
            self.executor_type, PhysicallySimulatedPlanExecutor
        )
        if self.simulated_perception is not None and not physically_simulated:
            raise PerceptionWithoutPhysicalSimulation(executor_type=self.executor_type)
        if not physically_simulated:
            return
        if self.simulated_perception is not None:
            self.simulated_perception.mount_cameras(world=world)
        self.simulation = self.build_simulation(world=world)
        self.simulation.start_stepped_simulation()
        self.simulation.step_simulation(duration=self.settling_duration)
        if self.simulated_perception is not None:
            self.simulated_perception.start_perceiving(
                simulation=self.simulation, ros_node=self.ros_node
            )

    def create_executor(self, *, world: World) -> PlanExecutor:
        """
        :param world: The world the plan is performed in.
        :return: An executor of :attr:`executor_type`, set up the way this demonstration
            performs its plan in :attr:`simulation`, if there is one, showing its runs
            with :attr:`visualization`, paced by :attr:`real_time_factor` if it
            simulates kinematically, and whose plan captures the frames of
            :attr:`simulated_perception`.
        """
        executor_type = self.executor_type
        if self.real_time_factor is not None and issubclass(
            self.executor_type, KinematicallySimulatedPlanExecutor
        ):
            executor_type = partial(
                executor_type,
                pacer=SimulationPacer(real_time_factor=self.real_time_factor),
            )
        if self.simulation is not None:
            executor_type = partial(executor_type, simulation=self.simulation)
        if self.plan_adaptations is not None:
            executor_type = partial(
                executor_type, plan_adaptations=self.plan_adaptations
            )
        executor = executor_type(
            context=StatechartContext.with_extensions(
                world=world, extensions=self.build_context_extensions(world=world)
            ),
            ros_node=self.ros_node,
            collision_avoidance=self.collision_avoidance,
            debug=self.debug,
            extensions=[] if self.visualization is None else [self.visualization],
        )
        if self.simulated_perception is not None:
            # Added after the executor took the supplied extensions, so that the copies
            # of the world candidates are tried in do not take it over.
            executor.context.add_extension(
                extension=CameraFrameCapture(
                    capture_frame=self.simulated_perception.capture_frame
                )
            )
        if self.simulation_time_per_action is not None and isinstance(
            executor, SimulatedPlanExecutor
        ):
            executor.simulation_time_per_action = self.simulation_time_per_action
        return executor

    def run(self) -> World:
        """
        Acquire a world, and perform the plan against it.

        :return: The world the demonstration acted on.
        """
        try:
            world = self.acquire_world()
            self.start_simulation(world=world)
            for _ in range(self.repetitions):
                self.perform_plan(world=world)
        finally:
            self.tear_down()
        return world

    def perform_plan(self, *, world: World) -> None:
        """
        Perform the plan once against ``world``: the statechart of
        :meth:`build_statechart`, in one run of an executor.

        :param world: The world the plan is performed in.
        """
        self.execute_statechart(
            world=world,
            build_statechart=lambda context: self.build_statechart(context=context),
        )

    def execute_statechart(
        self,
        *,
        world: World,
        build_statechart: Callable[[StatechartContext], Statechart],
    ) -> None:
        """
        Run one statechart against ``world`` with a new executor, segmenting its events
        if :attr:`event_segmentation` asks for it.

        :param world: The world the statechart runs in.
        :param build_statechart: Builds the statechart in the executor's context.
        """
        executor = self.create_executor(world=world)
        statechart = build_statechart(executor.context)
        event_segmentation = (
            self.segment_events(world=world)
            if self.event_segmentation
            else nullcontext()
        )
        with event_segmentation:
            executor.compile(statechart=statechart)
            executor.execute()
        executor.close()

    def tear_down(self) -> None:
        """
        Stop :attr:`simulated_perception` and the physics, and release the ROS session if
        this demonstration started the ROS context.
        """
        if self.simulated_perception is not None:
            self.simulated_perception.stop_perceiving()
        if self.simulation is not None:
            self.simulation.stop_simulation()
            self.simulation = None
        if self.ros_session is None or not self.ros_session.owns_context:
            return
        self.ros_session.stop()
        self.ros_session = None
