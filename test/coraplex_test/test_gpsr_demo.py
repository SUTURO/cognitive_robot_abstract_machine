"""
Tests for the scene and the simulation of the GPSR demonstration.
"""

from __future__ import annotations

# %% Imports
import importlib.util
import sys
from dataclasses import dataclass
from datetime import timedelta
from pathlib import Path
from types import ModuleType

import numpy
import pytest
from typing_extensions import Iterator

from coraplex.demonstrations import RobotDemonstration
from coraplex.perception import CameraFrameCapture
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import (
    RealRobotPlanExecutor,
)
from coraplex.robot_plans.actions.composite.exceptions import NoFreeSpotInFrontOfPerson
from coraplex.robot_plans.actions.composite.searching import FindPersonAction
from coraplex.robot_plans.actions.composite.transporting import (
    ManipulationAtStandingPoseAction,
)
from coraplex.robot_plans.generated_commands import (
    ManipulationPlanner,
    PersonDetection,
)
from cramph.composites import Sequence, StatementNode
from cramph.context import StatechartContext
from robokudo.analysis_engine_process import AnalysisEngineProcess
from robokudo.io.simulated_camera import RoboKudoSimulatedPerception
from semantic_digital_twin.adapters.multi_sim import MujocoSim
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Pose,
    Pose2D,
)
from semantic_digital_twin.collision_checking.gripped_object_rules import (
    AllowCollisionWithGrippedObjects,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.semantic_annotations.semantic_annotations import Human
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import (
    Connection6DoF,
    FixedConnection,
)
from semantic_digital_twin.world_description.geometry import Box, Scale
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from semantic_digital_twin.world_description.world_entity import Body

from ..plan_running import robot_extensions, run_plan


# %% Fixtures


@pytest.fixture(scope="module")
def gpsr_demo() -> Iterator[ModuleType]:
    """
    The GPSR demonstration, loaded from its directory and importable by its name while
    the tests of this module run, so that copies of its worlds find its classes.
    """
    folder = Path(__file__).parents[2] / "coraplex" / "demos" / "coraplex_gpsr_demo"
    with pytest.MonkeyPatch.context() as patch:
        patch.syspath_prepend(str(folder))
        specification = importlib.util.spec_from_file_location(
            "gpsr_demo", folder / "demo.py"
        )
        module = importlib.util.module_from_spec(specification)
        patch.setitem(sys.modules, specification.name, module)
        specification.loader.exec_module(module)
        yield module


@pytest.fixture
def falling_box_world() -> World:
    """
    A world whose only link is a 10 cm box hanging free one metre above the root.
    """
    world = World()
    with world.modify_world():
        root = Body(name=PrefixedName("root"))
        world.add_body(root)
        box = Body(name=PrefixedName("box"))
        geometry = ShapeCollection(
            [Box(scale=Scale(0.1, 0.1, 0.1))], reference_frame=box
        )
        box.collision, box.visual = geometry, geometry
        world.add_connection(
            Connection6DoF.create_with_dofs(
                world=world,
                parent=root,
                child=box,
                parent_T_connection_expression=HomogeneousTransformationMatrix.from_xyz_rpy(
                    z=1.0, reference_frame=root
                ),
            )
        )
    return world


@pytest.fixture
def falling_box_simulation(
    gpsr_demo: ModuleType, falling_box_world: World
) -> Iterator[MujocoSim]:
    """
    A started, stepped and headless simulation of a box falling from one metre.
    """
    simulation = gpsr_demo.OncePerCallSyncedMujocoSim(
        world=falling_box_world, headless=True
    )
    simulation.start_stepped_simulation()
    yield simulation
    simulation.stop_simulation()


# %% Syncing once per call


def test_stepping_keeps_the_synchronizers_rate(
    falling_box_simulation: MujocoSim,
) -> None:
    """
    Stepping leaves the rate the synchronizer copies the physics into the world at as it
    was.
    """
    rate_before = 30.0
    falling_box_simulation.synchronizer.sync_rate_hz = rate_before

    falling_box_simulation.step_simulation(timedelta(milliseconds=100))

    assert falling_box_simulation.synchronizer.sync_rate_hz == rate_before


def test_stepping_shorter_than_half_a_physics_step_advances_no_time(
    falling_box_simulation: MujocoSim,
) -> None:
    """
    A duration that rounds to no physics step advances the simulation by none, as
    :meth:`MujocoSim.step_simulation` does.
    """
    step_size = falling_box_simulation.simulator.step_size
    time_before = falling_box_simulation.simulator.current_simulation_time

    falling_box_simulation.step_simulation(timedelta(seconds=step_size / 4))

    assert falling_box_simulation.simulator.current_simulation_time == time_before


def test_the_world_holds_the_physics_after_a_call(
    falling_box_simulation: MujocoSim, falling_box_world: World
) -> None:
    """
    After a call, the world holds where the physics moved the box to.
    """
    falling_box_simulation.step_simulation(timedelta(milliseconds=300))

    simulated_height = falling_box_simulation.simulator.get_body_position(
        body_name="box"
    ).result[2]
    world_height = float(falling_box_world.get_body_by_name("box").global_pose.z)
    assert world_height == pytest.approx(simulated_height)


# %% Setting up the demonstration


def test_demonstration_needs_a_plan(gpsr_demo: ModuleType) -> None:
    """
    A demonstration cannot be set up without the plan it carries out.
    """
    with pytest.raises(TypeError):
        gpsr_demo.GeneratedCommandDemonstration()


def test_demonstration_needs_the_spoken_instruction(gpsr_demo: ModuleType) -> None:
    """
    A demonstration cannot be set up without the instruction its plan was written for.
    """
    with pytest.raises(TypeError):
        gpsr_demo.GeneratedCommandDemonstration(json_plan='{"plans": []}')


# %% The scene of the demonstration


@pytest.fixture(scope="module")
def demonstration(gpsr_demo: ModuleType) -> RobotDemonstration:
    """
    The demonstration of a command without plans, run without a viewer or perception.
    """
    return gpsr_demo.GeneratedCommandDemonstration(
        json_plan='{"plans": []}', instruction="", headless=True
    )


@pytest.fixture(scope="module")
def demonstration_world(demonstration: RobotDemonstration) -> World:
    """
    The kitchen of the demonstration with the milk, the person and the HSR in it.
    """
    return demonstration.build_simulated_world()


def test_the_scene_is_specified_by_the_kitchen_of_the_demonstration(
    demonstration: RobotDemonstration,
) -> None:
    """
    The scene starts from the kitchen whose measurements place the person.
    """
    assert (
        demonstration.scene_specification().world_source
        is demonstration.kitchen_environment
    )


def test_milk_stands_at_the_front_edge_of_the_counter_top(
    gpsr_demo: ModuleType,
    demonstration_world: World,
) -> None:
    """
    The milk stands on the counter top, flush with the edge nearer to the robot.
    """
    root = demonstration_world.root
    milk_box = (
        demonstration_world.get_body_by_name(gpsr_demo.SceneName.MILK)
        .collision.as_bounding_box_collection_in_frame(root)
        .bounding_box()
    )
    counter_box = (
        demonstration_world.get_body_by_name(gpsr_demo.SceneName.COUNTER_TOP)
        .collision.as_bounding_box_collection_in_frame(root)
        .bounding_box()
    )
    front_edge_y = min(counter_box.min_y, counter_box.max_y, key=abs)
    assert milk_box.min_z == pytest.approx(counter_box.max_z)
    assert front_edge_y in (
        pytest.approx(milk_box.min_y),
        pytest.approx(milk_box.max_y),
    )


def test_person_stands_with_their_back_at_the_distance_from_the_window_sill(
    gpsr_demo: ModuleType, demonstration: RobotDemonstration, demonstration_world: World
) -> None:
    """
    The person's back keeps :attr:`person_distance_to_window` from the window sill.
    """
    human_box = (
        demonstration_world.get_body_by_name(gpsr_demo.SceneName.HUMAN)
        .collision.as_bounding_box_collection_in_frame(demonstration_world.root)
        .bounding_box()
    )
    window_wall = demonstration.kitchen_environment.measurements.window_wall
    assert human_box.max_x == pytest.approx(
        window_wall.sill_front_x - demonstration.person_distance_to_window
    )


def test_the_person_is_a_human_named_as_the_command_names_them(
    gpsr_demo: ModuleType,
    demonstration_world: World,
) -> None:
    """
    The person is a human the command can name with ``"person"``.
    """
    person = demonstration_world.get_semantic_annotation_by_name(
        gpsr_demo.SceneName.PERSON
    )
    assert isinstance(person, Human)


def test_robot_keeps_clear_of_objects_it_does_not_grip(
    gpsr_demo: ModuleType, demonstration_world: World
) -> None:
    """
    No object is exempt from collision avoidance by its name: until the robot grips the
    milk, it keeps clear of it like of the counter top.
    """
    collision_manager = demonstration_world.collision_manager
    collision_manager.update_collision_matrix()
    bodies_kept_clear_of_milk, bodies_kept_clear_of_counter_top = (
        {
            checked_body
            for check in collision_manager.collision_matrix.collision_checks
            if body in check.bodies()
            for checked_body in check.bodies()
            if checked_body is not body
        }
        for body in (
            demonstration_world.get_body_by_name(gpsr_demo.SceneName.MILK),
            demonstration_world.get_body_by_name(gpsr_demo.SceneName.COUNTER_TOP),
        )
    )
    assert bodies_kept_clear_of_counter_top
    assert bodies_kept_clear_of_milk == bodies_kept_clear_of_counter_top


def test_robot_may_touch_whatever_object_it_grips(demonstration_world: World) -> None:
    """
    The demonstration lets the robot touch the objects it grips, whichever they are.
    """
    [robot] = demonstration_world.get_semantic_annotations_by_type(HSRB)
    assert (
        AllowCollisionWithGrippedObjects(robot=robot)
        in demonstration_world.collision_manager.ignore_collision_rules
    )


def test_context_without_perception_gives_the_plan_its_robot(
    demonstration: RobotDemonstration, demonstration_world: World
) -> None:
    """
    Without perception, the plan's context only gives access to the robot.
    """
    [robot] = demonstration_world.get_semantic_annotations_by_type(HSRB)
    [extension] = demonstration.build_context_extensions(demonstration_world)
    assert isinstance(extension, RobotAccess)
    assert extension.robot is robot


# %% Finding the person in the scene


@pytest.fixture
def fresh_demonstration_world(demonstration: RobotDemonstration) -> World:
    """
    A kitchen of the demonstration of its own, which a test may change.
    """
    return demonstration.build_simulated_world()


@pytest.fixture
def finding_the_person(
    gpsr_demo: ModuleType, fresh_demonstration_world: World
) -> FindPersonAction:
    """
    A search for the person of the demonstration by its HSR.
    """
    return FindPersonAction(
        person=fresh_demonstration_world.get_semantic_annotation_by_name(
            gpsr_demo.SceneName.PERSON
        ),
        obstacle_clearance=0.0,
    )


def viewing_pose_the_robot_stands_at(
    finding: FindPersonAction, robot: AbstractRobot
) -> int:
    """
    :param finding: A finding the robot has carried out.
    :param robot: The robot.
    :return: The index in :meth:`FindPersonAction.viewing_poses` of the pose the robot
        stands at.
    """
    world = robot._world
    robot_position = robot.root.global_pose.position.to_np()[:2]
    distances = [
        numpy.linalg.norm(
            world.transform(viewing_pose.pose, world.root).position.to_np()[:2]
            - robot_position
        )
        for viewing_pose in finding.viewing_poses()
    ]
    nearest = int(numpy.argmin(distances))
    assert distances[nearest] < finding.viewing_distance_step / 2
    return nearest


def test_the_hsr_stands_at_the_minimum_viewing_distance_in_front_of_the_person(
    fresh_demonstration_world: World, finding_the_person: FindPersonAction
) -> None:
    """
    With nothing in the way, the HSR stands :attr:`minimum_viewing_distance` in front of
    the person in the kitchen.
    """
    [robot] = fresh_demonstration_world.get_semantic_annotations_by_type(HSRB)

    run_plan(finding_the_person, robot_extensions(robot))

    assert viewing_pose_the_robot_stands_at(finding_the_person, robot) == 0


def place_obstacle_in_front_of(
    *, person: Human, distance: float, depth: float, world: World
) -> None:
    """
    Put a box 10 cm wide and 30 cm high into `world`, centred `distance` in front of
    `person`.

    :param person: The person the box stands in front of.
    :param distance: How far in front of the person the centre of the box stands, in m.
    :param depth: How far the box reaches along the person's line of sight, in m.
    :param world: The world to put the box into.
    """
    obstacle = Body(
        name=PrefixedName("obstacle"),
        collision=ShapeCollection([Box(scale=Scale(depth, 0.1, 0.3))]),
    )
    with world.modify_world():
        world.add_connection(
            FixedConnection(
                parent=world.root,
                child=obstacle,
                parent_T_connection_expression=world.transform(
                    HomogeneousTransformationMatrix.from_xyz_rpy(
                        x=distance, reference_frame=person.root
                    ),
                    world.root,
                ),
            )
        )


def test_the_hsr_stands_farther_away_when_the_nearest_spot_is_blocked(
    fresh_demonstration_world: World, finding_the_person: FindPersonAction
) -> None:
    """
    A small object on the spot at the minimum viewing distance makes the HSR stand at a
    farther one of the viewing poses in front of the person in the kitchen.
    """
    [robot] = fresh_demonstration_world.get_semantic_annotations_by_type(HSRB)
    place_obstacle_in_front_of(
        person=finding_the_person.person,
        distance=finding_the_person.minimum_viewing_distance,
        depth=0.1,
        world=fresh_demonstration_world,
    )

    run_plan(finding_the_person, robot_extensions(robot))

    assert viewing_pose_the_robot_stands_at(finding_the_person, robot) > 0


def test_finding_the_person_fails_when_every_spot_in_front_of_them_is_blocked(
    fresh_demonstration_world: World, finding_the_person: FindPersonAction
) -> None:
    """
    An object covering every viewing distance in front of the person makes finding them
    fail, naming the finding that found no spot.
    """
    [robot] = fresh_demonstration_world.get_semantic_annotations_by_type(HSRB)
    place_obstacle_in_front_of(
        person=finding_the_person.person,
        distance=(
            finding_the_person.minimum_viewing_distance
            + finding_the_person.maximum_viewing_distance
        )
        / 2,
        depth=finding_the_person.maximum_viewing_distance
        - finding_the_person.minimum_viewing_distance,
        world=fresh_demonstration_world,
    )

    with pytest.raises(NoFreeSpotInFrontOfPerson) as raised:
        run_plan(finding_the_person, robot_extensions(robot))

    assert raised.value.finding is finding_the_person


# %% Picking up the milk in the scene


@pytest.fixture
def milk_planner(fresh_demonstration_world: World) -> ManipulationPlanner:
    """
    The planner of the manipulations of the HSR of the demonstration.
    """
    [robot] = fresh_demonstration_world.get_semantic_annotations_by_type(HSRB)
    return ManipulationPlanner(
        context=StatechartContext.with_extensions(
            world=fresh_demonstration_world, extensions=robot_extensions(robot)
        ),
        obstacle_clearance=0.0,
    )


def pick_up_the_milk(*, planner: ManipulationPlanner, gpsr_demo: ModuleType) -> Pose2D:
    """
    Run a pick-up of the milk whose standing pose and grasp are left open.

    :param planner: The planner of the HSR's manipulations.
    :param gpsr_demo: The demonstration module.
    :return: The standing pose the HSR picked the milk up from.
    """
    world = planner.context.world
    milk = world.get_semantic_annotation_by_name(gpsr_demo.SceneName.MILK)
    [robot] = world.get_semantic_annotations_by_type(HSRB)
    executor = run_plan(
        Sequence(nodes=[planner.pick_up(milk)]), robot_extensions(robot)
    )
    assert milk.root.parent_connection.parent is not world.root
    [statement] = [
        node
        for node in executor.statechart.get_nodes_by_type(node_type=StatementNode)
        if node.grounded_nodes
        and isinstance(node.grounded_nodes[-1], ManipulationAtStandingPoseAction)
    ]
    return statement.grounded_nodes[-1].standing_pose


def standing_poses_reaching_the_milk(
    *, planner: ManipulationPlanner, gpsr_demo: ModuleType
) -> list[numpy.ndarray]:
    """
    :param planner: The planner of the HSR's manipulations.
    :param gpsr_demo: The demonstration module.
    :return: The planar positions of the standing poses the HSR reaches the milk from
        now, in the order a pick-up tries them.
    """
    milk = planner.context.world.get_semantic_annotation_by_name(
        gpsr_demo.SceneName.MILK
    )
    return [
        standing_pose.to_np()[:2]
        for standing_pose in planner.standing_poses_reaching(
            target_pose=Pose(reference_frame=milk.root)
        )
    ]


def test_the_hsr_picks_up_the_milk_from_the_first_standing_pose_when_it_is_free(
    gpsr_demo: ModuleType, milk_planner: ManipulationPlanner
) -> None:
    """
    With nothing in the way, the HSR picks the milk up from the first standing pose.
    """
    [first_position, *_] = standing_poses_reaching_the_milk(
        planner=milk_planner, gpsr_demo=gpsr_demo
    )

    standing_pose = pick_up_the_milk(planner=milk_planner, gpsr_demo=gpsr_demo)

    assert numpy.allclose(standing_pose.to_np()[:2], first_position)


def test_the_hsr_picks_up_the_milk_from_another_standing_pose_when_the_first_is_blocked(
    gpsr_demo: ModuleType, milk_planner: ManipulationPlanner
) -> None:
    """
    An object put onto the first standing pose after the pick-up was planned makes the
    HSR pick the milk up from another one.
    """
    world = milk_planner.context.world
    [first_position, *_] = standing_poses_reaching_the_milk(
        planner=milk_planner, gpsr_demo=gpsr_demo
    )
    obstacle = Body(
        name=PrefixedName("obstacle"),
        collision=ShapeCollection([Box(scale=Scale(0.1, 0.1, 0.3))]),
    )
    with world.modify_world():
        world.add_connection(
            FixedConnection(
                parent=world.root,
                child=obstacle,
                parent_T_connection_expression=HomogeneousTransformationMatrix.from_xyz_rpy(
                    x=float(first_position[0]),
                    y=float(first_position[1]),
                    z=0.15,
                    reference_frame=world.root,
                ),
            )
        )

    standing_pose = pick_up_the_milk(planner=milk_planner, gpsr_demo=gpsr_demo)

    assert not numpy.allclose(standing_pose.to_np()[:2], first_position)


# %% Perceiving on the real robot


@dataclass
class RecordingAnalysisEngine(AnalysisEngineProcess):
    """
    An analysis engine that records being started and stopped instead of running
    RoboKudo.
    """

    analysis_engine: str = "human_detection"
    """
    The pipeline RoboKudo would run.
    """

    starts: int = 0
    """
    How often the engine was started.
    """

    stops: int = 0
    """
    How often the engine was stopped.
    """

    def start(self, timeout: timedelta = timedelta(minutes=2)) -> None:
        self.starts += 1

    def stop(self) -> None:
        self.stops += 1


@pytest.fixture
def analysis_engine() -> RecordingAnalysisEngine:
    """
    A recording analysis engine, neither started nor stopped yet.
    """
    return RecordingAnalysisEngine()


@pytest.fixture
def real_robot_demonstration(
    gpsr_demo: ModuleType, analysis_engine: RecordingAnalysisEngine
) -> RobotDemonstration:
    """
    The demonstration of a command without plans on the real robot, with perception.
    """
    return gpsr_demo.GeneratedCommandDemonstration(
        json_plan='{"plans": []}',
        instruction="",
        executor_type=RealRobotPlanExecutor,
        analysis_engine=analysis_engine,
    )


def test_real_robot_run_starts_the_analysis_engine_on_the_real_camera(
    real_robot_demonstration: RobotDemonstration,
    analysis_engine: RecordingAnalysisEngine,
    demonstration_world: World,
) -> None:
    """
    Without a simulation, the analysis engine is started on its own, to look through the
    real head camera.
    """
    real_robot_demonstration.start_simulation(demonstration_world)

    assert analysis_engine.starts == 1
    assert real_robot_demonstration.started_perception is analysis_engine


def test_real_robot_context_lets_the_plan_detect_people_without_capturing_frames(
    real_robot_demonstration: RobotDemonstration,
    analysis_engine: RecordingAnalysisEngine,
    demonstration_world: World,
) -> None:
    """
    On the real robot the plan's context gives access to the robot and to detecting
    people, and captures no simulated camera frame.
    """
    real_robot_demonstration.start_simulation(demonstration_world)

    [robot_access, person_detection] = (
        real_robot_demonstration.build_context_extensions(demonstration_world)
    )

    assert isinstance(robot_access, RobotAccess)
    assert isinstance(person_detection, PersonDetection)
    assert person_detection.query is real_robot_demonstration.query


def test_tearing_down_a_real_robot_run_stops_the_analysis_engine(
    real_robot_demonstration: RobotDemonstration,
    analysis_engine: RecordingAnalysisEngine,
    demonstration_world: World,
) -> None:
    """
    Tearing down stops the analysis engine the run started, once.
    """
    real_robot_demonstration.start_simulation(demonstration_world)

    real_robot_demonstration.tear_down()

    assert analysis_engine.stops == 1
    assert real_robot_demonstration.started_perception is None


def test_tearing_down_before_perception_started_stops_nothing(
    real_robot_demonstration: RobotDemonstration,
    analysis_engine: RecordingAnalysisEngine,
) -> None:
    """
    A run that failed before its perception started has no analysis engine to stop.
    """
    real_robot_demonstration.tear_down()

    assert analysis_engine.stops == 0


# %% Perceiving in simulation


@pytest.fixture
def simulated_demonstration(
    gpsr_demo: ModuleType, analysis_engine: RecordingAnalysisEngine
) -> RobotDemonstration:
    """
    The demonstration of a command without plans in MuJoCo, with perception.
    """
    return gpsr_demo.GeneratedCommandDemonstration(
        json_plan='{"plans": []}',
        instruction="",
        analysis_engine=analysis_engine,
    )


def test_simulated_run_perceives_through_the_simulated_head_camera(
    simulated_demonstration: RobotDemonstration,
    analysis_engine: RecordingAnalysisEngine,
) -> None:
    """
    In a physically simulated run, the analysis engine runs inside the simulated
    perception of the demonstration, which starts and stops it.
    """
    assert isinstance(
        simulated_demonstration.simulated_perception, RoboKudoSimulatedPerception
    )
    assert (
        simulated_demonstration.simulated_perception.analysis_engine is analysis_engine
    )


def test_capturing_frames_survives_rebinding_to_a_world_copy(
    simulated_demonstration: RobotDemonstration, demonstration_world: World
) -> None:
    """
    A statement trial rebinds the context extensions to a copy of the world; the frame
    capture of the copy captures through the same simulated perception.
    """
    perception = simulated_demonstration.simulated_perception
    capture = CameraFrameCapture(capture_frame=perception.capture_frame)

    rebound = demonstration_world.rebind_world_entities(capture)

    assert rebound.capture_frame.__self__ is perception
