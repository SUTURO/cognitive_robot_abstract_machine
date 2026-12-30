#!/usr/bin/env python
"""
How the SUTURO GPSR demonstration turns the steps of a plan into what the HSR does.

Run it from the root of the repository, with ROS 2 and the ROS workspace sourced::

    python -m pytest coraplex/demos/suturo_gpsr_demo/tests/gpsr_demo_test.py
"""

from __future__ import annotations

# %% imports
import importlib.util
import math
import sys
from contextlib import closing
from dataclasses import dataclass, field
from datetime import datetime, timedelta
from pathlib import Path
from threading import Event
from types import ModuleType
from unittest.mock import MagicMock, call

import numpy
import pytest
from typing_extensions import Any, Callable, Iterator

from coraplex import demonstrations
from coraplex.perception import RoboKudoQuerying
from coraplex.plans.executors import KinematicallySimulatedPlanExecutor, PlanExecutor
from coraplex.plans.failures import MotionExceededSimulationTimeLimit
from coraplex.pumas_navigation import PumasNavigateAction
from coraplex.robot_plans.actions.composite.searching import (
    SearchRoomAction,
    SearchSurfaceAction,
)
from coraplex.robot_plans.actions.composite.transporting import MoveAndPlaceAction
from coraplex.robot_plans.actions.core.navigation import (
    LocalizeAction,
    LookAtAction,
    NavigateAction,
    PathPlanningNavigateAction,
)
from coraplex.robot_plans.actions.core.robot_body import (
    MoveManipulatorAction,
    ParkArmsAction,
)
from coraplex.robot_plans.actions.core.speech import TalkAction
from cramph.composites import Sequence, StatementNode
from cramph.context import StatechartContext
from cramph.data_types import LifeCycleValue
from cramph.node import StatechartNode
from cramph.statechart import Statechart
from cramph.threaded_nodes import FunctionCall
from cramspeech.piper import Speaker
from cramspeech.planning_core.plan_language import (
    CommandPlan,
    InstructionPlan,
    PersonReference,
    PlaceStep,
    PlanStep,
    SayStep,
    SayToken,
)
from cramspeech.speech_recognizer import SpeechRecognizer
from giskardpy.motion_statechart.monitors.sensor_monitors import PassageClear
from krrood.entity_query_language.backends import (
    EntityQueryLanguageGenerativeBackend,
)
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Pose3Dimensional,
)
from robokudo.io.simulated_camera import RoboKudoSimulatedPerception
from semantic_digital_twin.adapters.multi_sim import MujocoSim
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.reasoning.queries import find_the_room_of_an_object
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.mixins import (
    HasRootKinematicStructureEntity,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Bottle,
    Cereal,
    Kitchen,
    LivingRoom,
    Milk,
    Wall,
)
from semantic_digital_twin.specifications.connections import Connection6DoFSpecification
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.geometry import Scale
from semantic_digital_twin.world_description.world_entity import Body

pytestmark = pytest.mark.skipif(
    not HSRB.is_description_installed(),
    reason="The description of the HSR is not installed",
)


# %% the demonstration and its world
def load_script(name: str, *, folder_name: str = "suturo_gpsr_demo") -> ModuleType:
    """
    :param name: The name of a script of a demonstration.
    :param folder_name: The folder of the demonstration.
    :return: The module of the script, which finds the scripts beside it.
    """
    folder = Path(__file__).parents[2] / folder_name
    specification = importlib.util.spec_from_file_location(
        f"{folder_name}_{name}", folder / f"{name}.py"
    )
    module = importlib.util.module_from_spec(specification)
    with pytest.MonkeyPatch.context() as patch:
        patch.syspath_prepend(str(folder))
        patch.delitem(sys.modules, "demo", raising=False)
        patch.setitem(sys.modules, specification.name, module)
        specification.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def gpsr_demo() -> ModuleType:
    """
    The script that simulates the demonstration kinematically.
    """
    return load_script("demo")


def create_without_physics(gpsr_demo: ModuleType, **settings: Any) -> Any:
    """
    :param gpsr_demo: The script of the demonstration.
    :param settings: Further fields of the demonstration.
    :return: The demonstration without MuJoCo, RoboKudo and a planner.
    """
    return gpsr_demo.GpsrDemonstration(
        plan_model=None,
        executor_type=KinematicallySimulatedPlanExecutor,
        mapper_type=gpsr_demo.LookupStepMapper,
        **settings,
    )


@pytest.fixture(scope="module")
def demonstration(gpsr_demo: ModuleType) -> Any:
    """
    The demonstration with the robot in the kitchen already, without a planner since no
    instruction is given.
    """
    return create_without_physics(gpsr_demo, robot_start=Pose3Dimensional())


@pytest.fixture(scope="module")
def kitchen(demonstration: Any) -> World:
    """
    The kitchen with the objects, the operator and the HSR.
    """
    return demonstration.build_simulated_world()


@pytest.fixture
def mapper(demonstration: Any, kitchen: World) -> Any:
    """
    A mapper for a command that starts in the kitchen.
    """
    return demonstration.create_mapper(world=kitchen)


def read_steps(*calls: str) -> list[PlanStep]:
    """
    :param calls: The calls of one command.
    :return: The steps of the command.
    """
    [command] = InstructionPlan.read_python_text(text="\n".join(calls)).commands
    return list(command.steps)


# %% the entrance


@pytest.fixture
def demonstration_outside(gpsr_demo: ModuleType) -> Iterator[Any]:
    """
    A demonstration of its own, whose robot starts where the script puts it and gives up
    waiting after a moment.
    """
    demonstration = create_without_physics(
        gpsr_demo, speaker=None, simulation_time_per_action=timedelta(seconds=0.6)
    )
    yield demonstration
    demonstration.tear_down()


def test_the_robot_waits_outside_until_the_door_is_open(
    demonstration_outside: Any,
) -> None:
    """
    It stays outside while something fills the doorway, and drives in afterwards.
    """
    world = demonstration_outside.acquire_world()
    [robot] = world.get_semantic_annotations_by_type(semantic_annotation_type=HSRB)
    with world.modify_world():
        door = Wall.create_with_new_body_in_world(
            name="closed_door",
            world=world,
            world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=-0.03, reference_frame=world.root
            ),
            scale=Scale(x=0.04, y=0.8, z=1.0),
            parent_connection_specification=Connection6DoFSpecification(),
        )

    with pytest.raises(MotionExceededSimulationTimeLimit):
        demonstration_outside.enter_once_the_door_is_open(world=world)
    room_before = find_the_room_of_an_object(semantic_annotation=robot)
    door.root.parent_connection.origin = (
        HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=0.4, y=0.7, yaw=numpy.pi / 2, reference_frame=world.root
        )
    )
    demonstration_outside.enter_once_the_door_is_open(world=world)

    assert room_before is None
    assert isinstance(find_the_room_of_an_object(semantic_annotation=robot), Kitchen)


def test_a_robot_in_the_kitchen_does_not_wait_for_the_door(
    demonstration: Any, kitchen: World, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    After a restart, it stands behind the door already.
    """
    attempt_actions = MagicMock()
    monkeypatch.setattr(demonstration, "attempt_actions", attempt_actions)

    demonstration.enter_once_the_door_is_open(world=kitchen)

    attempt_actions.assert_not_called()


# %% people


@pytest.mark.parametrize("in_physics", [True, False])
def test_robokudo_is_asked_for_people_where_it_runs(
    gpsr_demo: ModuleType, kitchen: World, in_physics: bool
) -> None:
    """
    It looks through the camera the robot turns to the person.
    """
    demonstration = (
        gpsr_demo.GpsrDemonstration(plan_model=None)
        if in_physics
        else create_without_physics(gpsr_demo)
    )

    mapper = demonstration.create_mapper(world=kitchen)

    assert mapper.asks_robokudo_for_people == in_physics
    assert isinstance(
        mapper.robot.get_default_camera(), RoboKudoSimulatedPerception.camera_type
    )


@pytest.mark.parametrize(
    ("looks_until_seen", "expected_looks"), [(1, 1), (3, 3), (9, 5)]
)
def test_the_robot_looks_for_the_operator_until_it_sees_them(
    demonstration: Any,
    kitchen: World,
    monkeypatch: pytest.MonkeyPatch,
    looks_until_seen: int,
    expected_looks: int,
) -> None:
    """
    After a while it asks its question anyway, as the operator may stand beside it.
    """
    looks = []

    def look(*, step: PlanStep, **_: Any) -> SayToken | None:
        """
        :return: Nothing once the operator has arrived.
        """
        looks.append(step)
        return None if len(looks) >= looks_until_seen else SayToken.CANNOT_DO

    monkeypatch.setattr(demonstration, "perform_step", look)

    demonstration.drive_to_operator(world=kitchen)

    assert looks == read_steps('navigate(person="operator")') * expected_looks


@pytest.mark.parametrize(
    ("instruction", "calls", "expected_calls"),
    [
        (
            "Tell me the time.",
            ['navigate(location="desk_1")', 'say(text="<time>")'],
            [
                'navigate(location="desk_1")',
                'navigate(person="operator")',
                'say(text="<time>")',
            ],
        ),
        (
            "Find me a cup.",
            ['find(object="cup")'],
            ['find(object="cup")', 'navigate(person="operator")'],
        ),
        (
            "Tell me the time.",
            ['navigate(person="operator")', 'say(text="<time>")'],
            ['navigate(person="operator")', 'say(text="<time>")'],
        ),
        (
            "Name the time at the desk.",
            ['navigate(location="desk_1")', 'say(text="<time>")'],
            ['navigate(location="desk_1")', 'say(text="<time>")'],
        ),
        (
            "Give me the milk, then count the cups.",
            [
                'give(object="milk", person="operator")',
                "",
                'count(object="cup")',
                'say(text="<result>")',
            ],
            [
                'give(object="milk", person="operator")',
                "",
                'count(object="cup")',
                'navigate(person="operator")',
                'say(text="<result>")',
            ],
        ),
        (
            "Tell me the time, then greet somebody.",
            [
                'say(text="<time>")',
                "",
                'find(person="person")',
                'say(text="<greeting>")',
            ],
            [
                'say(text="<time>")',
                "",
                'find(person="person")',
                'say(text="<greeting>")',
            ],
        ),
    ],
)
def test_the_robot_returns_to_an_operator_who_says_me(
    gpsr_demo: ModuleType, instruction: str, calls: list[str], expected_calls: list[str]
) -> None:
    """
    It returns before it reports, unless the last command already leads to somebody.
    """
    plan = InstructionPlan.read_python_text(text="\n".join(calls))

    returning_plan = gpsr_demo.add_return_to_operator(
        plan=plan, instruction=instruction
    )

    assert returning_plan == InstructionPlan.read_python_text(
        text="\n".join(expected_calls)
    )


# %% furniture the operator did not name
@pytest.mark.parametrize(
    ("instruction", "calls", "expected_location"),
    [
        (
            "Find a milk in the kitchen then take it and bring it to me.",
            ['navigate(location="kitchen_island_1")', 'find(object="milk")'],
            "kitchen_1",
        ),
        (
            "Bring me a milk from the kitchen island.",
            ['navigate(location="kitchen_island_1")', 'find(object="milk")'],
            "kitchen_island_1",
        ),
        (
            "Find a cereal in the bedroom.",
            ['navigate(location="bedroom_1")', 'find(object="cereal")'],
            "bedroom_1",
        ),
        (
            "Go to the living room and say the time.",
            ['navigate(location="desk_1")', 'say(text="<time>")'],
            "desk_1",
        ),
    ],
)
def test_the_robot_searches_the_room_unless_the_operator_named_the_furniture(
    gpsr_demo: ModuleType,
    mapper: Any,
    instruction: str,
    calls: list[str],
    expected_location: str,
) -> None:
    """
    The plan model names the furniture it knows the object on, which is no search.
    """
    plan = InstructionPlan.read_python_text(text="\n".join(calls))

    searching_plan = gpsr_demo.replace_unnamed_furniture_by_its_room(
        plan=plan, instruction=instruction, named_world=mapper.named_world
    )

    assert searching_plan == InstructionPlan.read_python_text(
        text="\n".join([f'navigate(location="{expected_location}")', calls[1]])
    )


# %% searching
def stand_in_the_kitchen(mapper: Any) -> None:
    """
    Put the robot where it stands after it drove to the kitchen, whose surfaces are
    then, from near to far, the counter top and the kitchen island.

    :param mapper: What turns steps into actions of the robot.
    """
    [drive_to_the_kitchen] = read_steps('navigate(location="kitchen_1")')
    *_, drive = mapper.create_actions(step=drive_to_the_kitchen)
    mapper.robot.root.parent_connection.origin = (
        drive.planar_goal_pose.pose.to_coordinate_change()
    )


@pytest.fixture
def running_demonstration(gpsr_demo: ModuleType) -> Iterator[Any]:
    """
    A demonstration of its own that can carry out steps.
    """
    demonstration = create_without_physics(
        gpsr_demo,
        speaker=None,
        robot_start=Pose3Dimensional(),
    )
    yield demonstration
    demonstration.tear_down()


def test_the_robot_looks_along_one_surface_after_the_other_until_it_sees_the_milk(
    running_demonstration: Any,
) -> None:
    """
    The milk stands on the second surface, where only the last look takes it in.
    """
    world = running_demonstration.acquire_world()
    mapper = running_demonstration.create_mapper(world=world)
    stand_in_the_kitchen(mapper)
    [find] = read_steps('find(object="milk")')
    actions = mapper.create_actions(step=find)

    with closing(running_demonstration.create_executor(world=world)) as executor:
        statechart = Statechart(context=executor.context)
        statechart.add_node(node=Sequence(nodes=actions))
        executor.compile(statechart=statechart)
        outcome = executor.attempt()

    [search] = [action for action in actions if isinstance(action, SearchRoomAction)]
    assert outcome.succeeded
    failed, succeeded = LifeCycleValue.FAILED, LifeCycleValue.SUCCEEDED
    assert {
        surface.name.name: [look.life_cycle_state for look in surface_search.looks]
        for surface, surface_search in search.search_of_surface.items()
    } == {
        "counter_top": [failed, failed, failed],
        "sideboard": [failed, failed, succeeded],
    }


# %% looking up objects
@pytest.mark.parametrize(
    ("location", "name", "expected_sentence"),
    [
        (
            "cooking_table_1",
            "cereal",
            "The cereal is in the bedroom, on the cooking table.",
        ),
        ("desk_1", "cup", "The cup is in the living room, on the desk."),
    ],
)
def test_the_world_tells_where_an_object_on_named_furniture_is(
    mapper: Any, location: str, name: str, expected_sentence: str
) -> None:
    """
    The robot stands there already, so it only looks at the object.
    """
    wanted = mapper.context.world.get_semantic_annotation_by_name(name=name)
    mapper.location_identifier = location
    [find] = read_steps(f'find(object="{name}")')

    look, talk = mapper.create_actions(step=find)

    assert isinstance(look, LookAtAction)
    assert look.look_target.reference_frame is wanted.root
    assert talk.sentence == expected_sentence
    assert mapper.found_object is wanted


def test_the_nearest_of_two_boxes_on_named_furniture_is_the_one_found(
    gpsr_demo: ModuleType, running_demonstration: Any
) -> None:
    """
    A second box, spawned later, stands on the same table closer to the robot.
    """
    world = running_demonstration.acquire_world()
    mapper = running_demonstration.create_mapper(world=world)
    [first_cereal] = world.get_semantic_annotations_by_type(
        semantic_annotation_type=Cereal
    )
    drive_to_the_table, find = read_steps(
        'navigate(location="cooking_table_1")', 'find(object="cereal")'
    )
    *_, drive = mapper.create_actions(step=drive_to_the_table)
    mapper.robot.root.parent_connection.origin = (
        drive.planar_goal_pose.pose.to_coordinate_change()
    )
    nearer_cereal = gpsr_demo.SceneFile.CEREAL.object_specification(
        annotation_type=Cereal
    ).spawn(world=world)
    first_position = first_cereal.root.global_pose.to_np()[:3, 3]
    robot_position = mapper.robot.root.global_pose.to_np()[:3, 3]
    x, y, _ = first_position + 0.2 * (robot_position - first_position)
    nearer_cereal.root.parent_connection.origin = (
        HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=x, y=y, z=first_position[2], reference_frame=world.root
        )
    )

    mapper.create_actions(step=find)

    assert mapper.found_object is nearer_cereal


@pytest.mark.parametrize(
    ("location", "call", "expected_search"),
    [
        ("kitchen_1", 'find(object="milk")', SearchRoomAction),
        ("bedroom_1", 'find(object="cereal")', SearchRoomAction),
        (
            "coffee_table_1",
            'find(object="object", superlative="biggest")',
            SearchSurfaceAction,
        ),
    ],
)
def test_the_camera_searches_where_the_plan_names_only_a_room_or_compares(
    mapper: Any, location: str, call: str, expected_search: type[StatechartNode]
) -> None:
    """
    The world is not asked where the object is.
    """
    mapper.location_identifier = location
    [find] = read_steps(call)

    *_, search, _ = mapper.create_actions(step=find)

    assert isinstance(search, expected_search)


def test_an_object_that_is_not_on_the_named_furniture_is_not_found(
    mapper: Any,
) -> None:
    """
    The cereal is on the cooking table and not on the desk.
    """
    mapper.location_identifier = "desk_1"
    [find] = read_steps('find(object="cereal")')

    assert mapper.create_actions(step=find) is SayToken.NOT_FOUND


# %% holding an object without attaching it
def test_the_robot_puts_down_what_its_fingers_hold_by_friction_alone(
    gpsr_demo: ModuleType, kitchen: World
) -> None:
    """
    In MuJoCo, the milk between the fingers hangs on no hand.
    """
    demonstration = gpsr_demo.GpsrDemonstration(plan_model=None)
    mapper = demonstration.create_mapper(world=kitchen)
    [milk] = kitchen.get_semantic_annotations_by_type(semantic_annotation_type=Milk)
    stood_at = milk.root.parent_connection.origin
    hand_pose = mapper.arm.end_effector.tool_frame.global_pose
    milk.root.parent_connection.origin = hand_pose.to_coordinate_change()
    [place] = read_steps('place(object="milk", location="counter_top_1")')

    placing, _ = mapper.create_actions(step=place)
    milk.root.parent_connection.origin = stood_at

    assert placing._type_ is MoveAndPlaceAction
    assert mapper.held_object is None


def test_what_the_fingers_hold_is_not_compared_with_what_is_searched_for(
    gpsr_demo: ModuleType, kitchen: World
) -> None:
    """
    The robot still looks at the coffee table while it carries something for another
    task.
    """
    demonstration = gpsr_demo.GpsrDemonstration(plan_model=None)
    mapper = demonstration.create_mapper(world=kitchen)
    mapper.location_identifier = "coffee_table_1"
    [milk] = kitchen.get_semantic_annotations_by_type(semantic_annotation_type=Milk)
    stood_at = milk.root.parent_connection.origin
    hand_pose = mapper.arm.end_effector.tool_frame.global_pose
    milk.root.parent_connection.origin = hand_pose.to_coordinate_change()
    [find] = read_steps('find(object="object", superlative="biggest")')

    mapper.create_actions(step=find)
    held_object = mapper.held_object
    milk.root.parent_connection.origin = stood_at

    assert held_object is milk
    assert isinstance(mapper.found_object, Bottle)
    assert mapper.last_answer == "bottle"


# %% the rooms of a command
def test_a_command_holds_its_object_from_the_pick_up_to_the_giving(
    demonstration: Any, kitchen: World
) -> None:
    """
    The cup is picked up in the living room and given in the kitchen, where the robot
    also starts.
    """
    plan = InstructionPlan.read_python_text(
        text="""\
navigate(location="desk_1")
find(object="cup")
pick_up(object="cup")
give(object="cup", person="operator")
say(text="<time>")"""
    )

    [command] = demonstration.split_by_room(
        plan=plan, instruction="Bring the cup.", position=None, world=kitchen
    )

    at_the_desk, at_the_operator = command.steps
    assert at_the_desk.rooms == {LivingRoom}
    assert at_the_operator.rooms == {Kitchen}
    [carry] = command.carries
    assert (carry.pick_up, carry.put_down) == (at_the_desk, at_the_operator)


def test_a_command_holds_its_object_no_longer_than_to_the_giving(
    demonstration: Any, kitchen: World
) -> None:
    """
    The hand is empty on the way back to the living room, so another command may use it.
    """
    plan = InstructionPlan.read_python_text(
        text="""\
navigate(location="desk_1")
pick_up(object="cup")
give(object="cup", person="operator")
navigate(location="desk_1")
say(text="<time>")"""
    )

    [command] = demonstration.split_by_room(
        plan=plan, instruction="Bring the cup.", position=None, world=kitchen
    )

    at_the_desk, at_the_operator, _ = command.steps
    [carry] = command.carries
    assert (carry.pick_up, carry.put_down) == (at_the_desk, at_the_operator)


def test_a_command_starts_where_the_one_before_it_ends(
    demonstration: Any, kitchen: World
) -> None:
    """
    The person to greet is the one in the living room, not somebody in the kitchen,
    where the robot is when it plans.
    """
    plan = InstructionPlan.read_python_text(
        text="""\
navigate(location="desk_1")

find(person="person")"""
    )

    _, greeting = demonstration.split_by_room(
        plan=plan,
        instruction="Go to the desk, then find somebody.",
        position=None,
        world=kitchen,
    )

    [stay] = greeting.steps
    assert stay.rooms == {LivingRoom}
    assert stay.mapper.location_identifier == "desk_1"


def test_only_the_command_that_cannot_be_done_is_given_up(
    demonstration: Any, kitchen: World, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    The robot says so and leaves out the rest of that command, also in later rooms.
    """
    plan = InstructionPlan.read_python_text(
        text="""\
navigate(location="desk_1")
find(object="cup")
navigate(location="cooking_table_1")

navigate(location="coffee_table_1")
say(text="<time>")"""
    )
    [to_the_desk, find_the_cup, _], [to_the_table, tell_the_time] = (
        command.steps for command in plan.commands
    )
    performed = []

    def perform_step(*, step: PlanStep, mapper: Any) -> SayToken | None:
        """
        :return: That the cup was not found.
        """
        performed.append(step)
        return SayToken.NOT_FOUND if step == find_the_cup else None

    monkeypatch.setattr(demonstration, "perform_step", perform_step)
    monkeypatch.setattr(demonstration, "build_instruction_plan", lambda **_: plan)

    demonstration.perform_instructions(instructions=[""], world=kitchen)

    assert performed == [
        to_the_desk,
        find_the_cup,
        SayStep(text=SayToken.NOT_FOUND),
        to_the_table,
        tell_the_time,
    ]


@pytest.mark.parametrize(
    ("excuses", "expected_attempt_count", "is_done"),
    [
        ([None], 1, True),
        ([SayToken.CANNOT_DO, None], 2, True),
        ([SayToken.CANNOT_DO, SayToken.CANNOT_DO], 2, False),
        ([SayToken.NOT_FOUND], 1, False),
    ],
    ids=["at once", "at the second attempt", "never", "not found"],
)
def test_a_step_that_failed_is_tried_once_more_unless_it_was_a_search(
    demonstration: Any,
    kitchen: World,
    monkeypatch: pytest.MonkeyPatch,
    excuses: list[SayToken | None],
    expected_attempt_count: int,
    is_done: bool,
) -> None:
    """
    A search has already looked at every surface twice.
    """
    [step] = read_steps('navigate(location="desk_1")')
    remaining_excuses = iter(excuses)
    attempts = []

    def perform_step(*, step: PlanStep, mapper: Any) -> SayToken | None:
        """
        :return: The next of the excuses, none for what the robot says about them.
        """
        if isinstance(step, SayStep):
            return None
        attempts.append(step)
        return next(remaining_excuses)

    monkeypatch.setattr(demonstration, "perform_step", perform_step)
    [command] = demonstration.split_by_room(
        plan=InstructionPlan(commands=(CommandPlan(steps=(step,)),)),
        instruction="",
        position=None,
        world=kitchen,
    )

    assert demonstration.perform_stay(stay=command.steps[0]) == is_done
    assert len(attempts) == expected_attempt_count


def test_an_object_still_in_the_hand_is_put_down_before_the_next_pick_up(
    demonstration: Any, holding_kitchen: World, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    A full hand could pick up nothing else.
    """
    plan = InstructionPlan.read_python_text(
        text="""\
navigate(location="coffee_table_1")

navigate(location="counter_top_1")
pick_up(object="knife")"""
    )
    [[to_the_table], [_, pick_up]] = (command.steps for command in plan.commands)
    performed = []

    def perform_step(*, step: PlanStep, mapper: Any) -> SayToken | None:
        """
        :return: That the robot does not get to the coffee table.
        """
        performed.append(step)
        return SayToken.CANNOT_DO if step == to_the_table else None

    monkeypatch.setattr(demonstration, "perform_step", perform_step)
    monkeypatch.setattr(demonstration, "build_instruction_plan", lambda **_: plan)

    demonstration.perform_instructions(instructions=[""], world=holding_kitchen)

    put_down = performed[performed.index(pick_up) - 1]
    mapper = demonstration.create_mapper(world=holding_kitchen)
    assert isinstance(put_down, PlaceStep)
    assert put_down.location == mapper.find_room_identifier(item=mapper.robot)
    assert isinstance(mapper.create_actions(step=put_down), list)


def test_the_person_takes_what_the_robot_gives_in_simulation(
    demonstration: Any, holding_kitchen: World, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    Nobody moves there, so the milk is put on furniture for them and the hand is free.
    """
    plan = InstructionPlan.read_python_text(
        text='give(object="milk", person="operator")'
    )
    [milk] = holding_kitchen.get_semantic_annotations_by_type(
        semantic_annotation_type=Milk
    )
    monkeypatch.setattr(demonstration, "perform_step", MagicMock(return_value=None))
    monkeypatch.setattr(demonstration, "build_instruction_plan", lambda **_: plan)

    demonstration.perform_instructions(instructions=[""], world=holding_kitchen)

    mapper = demonstration.create_mapper(world=holding_kitchen)
    assert mapper.held_object is None
    assert mapper.named_world.find_surface_under(item=milk) is not None


def test_a_command_given_up_leaves_what_the_hand_carries_for_another(
    demonstration: Any, holding_kitchen: World, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    The spoon is looked for in the living room while the hand carries the milk of the
    other command from there to the kitchen.
    """
    plan = InstructionPlan.read_python_text(
        text="""\
navigate(location="desk_1")
find(object="milk")
pick_up(object="milk")
navigate(location="kitchen_island_1")
place(object="milk", location="kitchen_island_1")

navigate(location="coffee_table_1")
find(object="spoon")"""
    )
    [[*_, to_the_island, place_the_milk], [_, find_the_spoon]] = (
        command.steps for command in plan.commands
    )
    performed = []

    def perform_step(*, step: PlanStep, mapper: Any) -> SayToken | None:
        """
        :return: That the spoon was not found.
        """
        performed.append(step)
        return SayToken.NOT_FOUND if step == find_the_spoon else None

    monkeypatch.setattr(demonstration, "perform_step", perform_step)
    monkeypatch.setattr(demonstration, "build_instruction_plan", lambda **_: plan)

    demonstration.perform_instructions(instructions=[""], world=holding_kitchen)

    assert performed[performed.index(find_the_spoon) :] == [
        find_the_spoon,
        SayStep(text=SayToken.NOT_FOUND),
        to_the_island,
        place_the_milk,
    ]


@pytest.mark.parametrize(
    ("call", "position", "last_answer", "expected_sentence"),
    [
        (
            'count(object="cup")',
            "first",
            "1",
            "For the first task, the number of cups is 1.",
        ),
        ('count(object="cups")', None, "3", "The number of cups is 3."),
        (
            'find(object="object", superlative="biggest")',
            "third",
            "bottle",
            "For the third task, the biggest object is the bottle.",
        ),
        (
            'find(object="cup")',
            "second",
            "cup",
            "For the second task, the answer is cup.",
        ),
        (
            'count(object="cup")',
            "second",
            None,
            "For the second task: I have no result to report.",
        ),
        (
            'count(person="waving persons")',
            "first",
            "2",
            "For the first task, the number of waving persons is 2.",
        ),
        (
            'find_out(person="person", feature="pose")',
            None,
            "sitting",
            "The pose of the person is sitting.",
        ),
    ],
)
def test_an_answer_tells_what_it_is_the_answer_to(
    gpsr_demo: ModuleType,
    demonstration: Any,
    call: str,
    position: str | None,
    last_answer: str | None,
    expected_sentence: str,
) -> None:
    """
    The operator hears it long after asking, together with other answers.
    """
    introduction = gpsr_demo.introduce_answers(
        introduction=demonstration.introduction,
        command=CommandPlan(steps=tuple(read_steps(call))),
        position=None if position is None else gpsr_demo.TaskPosition(position),
    )

    sentence = introduction.create_sentence(
        text=SayToken.RESULT, last_answer=last_answer, now=datetime.now()
    )

    assert sentence == expected_sentence


def test_instructions_given_together_share_their_room_visits(
    demonstration: Any, kitchen: World, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    The living room is visited once, although an instruction for the bedroom was given
    between the two for the living room.
    """
    locations = ["coffee_table_1", "cooking_table_1", "desk_1"]
    performed = []
    monkeypatch.setattr(
        demonstration,
        "build_instruction_plan",
        lambda *, instruction, world: InstructionPlan.read_python_text(
            text=f'navigate(location="{instruction}")'
        ),
    )
    monkeypatch.setattr(
        demonstration,
        "perform_step",
        lambda *, step, mapper: performed.append(step.location),
    )

    demonstration.perform_instructions(instructions=locations, world=kitchen)

    assert sorted(performed) == sorted(locations)
    assert performed[1] != "cooking_table_1"


def test_instructions_without_a_plan_are_left_out(
    demonstration: Any, kitchen: World, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    The robot has already said that it cannot do them.
    """
    performed = []
    monkeypatch.setattr(demonstration, "build_instruction_plan", lambda **_: None)
    monkeypatch.setattr(
        demonstration, "perform_step", lambda **step: performed.append(step)
    )

    demonstration.perform_instructions(instructions=["", ""], world=kitchen)

    assert performed == []


# %% people the camera sees
def test_the_robot_looks_at_people_and_asks_robokudo_before_it_acts(
    demonstration: Any, mapper: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    What the step becomes depends on what RoboKudo saw.
    """
    events = MagicMock()
    events.create_actions.return_value = SayToken.NOT_FOUND
    monkeypatch.setattr(demonstration, "attempt_actions", events.attempt_actions)
    monkeypatch.setattr(demonstration, "ask_robokudo", events.ask_robokudo)
    monkeypatch.setattr(mapper, "create_person_query", events.create_person_query)
    monkeypatch.setattr(mapper, "create_look_at_people", events.create_look_at_people)
    monkeypatch.setattr(mapper, "remember_people", events.remember_people)
    monkeypatch.setattr(mapper, "create_actions", events.create_actions)
    [step] = read_steps('count(person="standing persons")')

    excuse = demonstration.perform_step(step=step, mapper=mapper)

    assert excuse is SayToken.NOT_FOUND
    assert events.mock_calls == [
        call.create_person_query(step=step),
        call.create_look_at_people(step=step),
        call.attempt_actions(
            actions=events.create_look_at_people.return_value,
            world=mapper.context.world,
        ),
        call.ask_robokudo(query=events.create_person_query.return_value),
        call.remember_people(step=step, designators=events.ask_robokudo.return_value),
        call.create_actions(step=step),
    ]


@pytest.mark.parametrize("is_simulated", [True, False], ids=["simulated", "real"])
def test_robokudo_gets_a_new_picture_before_it_is_asked(
    demonstration: Any, monkeypatch: pytest.MonkeyPatch, is_simulated: bool
) -> None:
    """
    The camera of the real robot sends its pictures by itself.
    """
    events = MagicMock()
    events.ask.return_value = ["somebody"]
    monkeypatch.setattr(RoboKudoQuerying, "ask", events.ask)
    monkeypatch.setattr(demonstration, "ros_session", MagicMock())
    monkeypatch.setattr(
        demonstration,
        "simulated_perception",
        events.perception if is_simulated else None,
    )
    query = MagicMock()

    answer = demonstration.ask_robokudo(query=query)

    capture = [call.perception.capture_frame()] if is_simulated else []
    assert events.mock_calls == [
        *capture,
        call.ask(requested=query.to_object_designator()),
    ]
    assert answer == ["somebody"]


def test_an_answer_keeps_the_number_of_its_task_after_a_skipped_one(
    gpsr_demo: ModuleType,
    demonstration: Any,
    kitchen: World,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """
    The third task stays the third if the robot did not understand the second.
    """
    position = gpsr_demo.TaskPosition
    split_by_room = MagicMock(return_value=[])
    monkeypatch.setattr(demonstration, "build_instruction_plan", MagicMock())
    monkeypatch.setattr(demonstration, "split_by_room", split_by_room)

    demonstration.perform_instructions(instructions=["", None, ""], world=kitchen)

    assert [call.kwargs["position"] for call in split_by_room.call_args_list] == [
        position.FIRST,
        position.THIRD,
    ]


def test_an_instruction_that_makes_no_sense_does_not_stop_the_others(
    demonstration: Any, kitchen: World, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    Only the instructions with a plan are carried out.
    """
    plans = {
        "Blue the of seven.": None,
        "Go to the desk.": InstructionPlan.read_python_text(
            text='navigate(location="desk_1")'
        ),
    }
    performed = []
    monkeypatch.setattr(
        demonstration,
        "build_instruction_plan",
        lambda *, instruction, world: plans[instruction],
    )
    monkeypatch.setattr(
        demonstration,
        "perform_step",
        lambda *, step, mapper: performed.append(step.location),
    )

    demonstration.perform_instructions(instructions=list(plans), world=kitchen)

    assert performed == ["desk_1"]


# %% the scene
def test_the_cupboard_has_no_doors_in_front_of_its_shelves(
    gpsr_demo: ModuleType,
) -> None:
    """
    The real robot acts in the same scene as the simulated one.

    Nothing describes what was taken off either, such as the way through a door.
    """
    scene = gpsr_demo.GpsrDemonstration(plan_model=None).build_scene()

    assert scene.get_semantic_annotation_by_name(name="cupboard").doors == []
    assert all(
        annotation.root.index is not None
        for annotation in scene.get_semantic_annotations_by_type(
            semantic_annotation_type=HasRootKinematicStructureEntity
        )
    )


# %% the real robot
@pytest.mark.parametrize("shows_windows", [True, False])
def test_robokudo_opens_its_windows_only_for_the_viewer(
    gpsr_demo: ModuleType, shows_windows: bool
) -> None:
    """
    Whoever leaves the windows out sees neither MuJoCo nor RoboKudo.
    """
    arguments = [] if shows_windows else [gpsr_demo.CommandLineOption.WITHOUT_WINDOWS]

    settings = start_with(*arguments, gpsr_demo=gpsr_demo)

    analysis_engine = settings["simulated_perception"].analysis_engine
    assert analysis_engine.shows_views == shows_windows


@pytest.fixture(scope="module")
def real_demonstration() -> Any:
    """
    The demonstration on the real HSR, without a planner since no instruction is given.
    """
    return load_script("real_demo").RealGpsrDemonstration(
        plan_model=None, analysis_engine=None
    )


@pytest.fixture
def holding_kitchen(gpsr_demo: ModuleType) -> World:
    """
    A kitchen of its own, where the robot holds the milk.
    """
    world = create_without_physics(
        gpsr_demo, robot_start=Pose3Dimensional()
    ).build_simulated_world()
    [robot] = world.get_semantic_annotations_by_type(semantic_annotation_type=HSRB)
    [milk] = world.get_semantic_annotations_by_type(semantic_annotation_type=Milk)
    tool_frame = robot.all_arms[0].end_effector.tool_frame
    with world.modify_world():
        world.move_branch(branch_root=milk.root, new_parent=tool_frame)
    milk.root.parent_connection.origin = HomogeneousTransformationMatrix3Dimensional(
        reference_frame=tool_frame
    )
    return world


@pytest.fixture
def mapper_for_the_real_robot(real_demonstration: Any, holding_kitchen: World) -> Any:
    """
    What turns plan steps into actions of the real HSR, which holds the milk.
    """
    return real_demonstration.create_mapper(world=holding_kitchen)


def test_the_kitchen_and_its_people_are_moved_to_where_they_are_on_the_lab_map(
    real_demonstration: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    The laser map has another origin than the kitchen, for every demonstration alike.
    """
    lab_map = World.create_with_root_body(root_body_name="map")
    monkeypatch.setattr(demonstrations, "join_shared_world", lambda *_, **__: lab_map)
    monkeypatch.setattr(real_demonstration, "ros_session", MagicMock())
    map_T_kitchen = (
        load_script("demo", folder_name="coraplex_hsr_pumas_navigation_demo")
        .IslandCornerDemonstration()
        .map_T_scene
    )

    world = real_demonstration.fetch_real_world()

    operator = world.get_semantic_annotation_by_name(name=PersonReference.OPERATOR)
    numpy.testing.assert_allclose(
        operator.root.global_pose.to_np(),
        map_T_kitchen.to_np()
        @ real_demonstration.people[PersonReference.OPERATOR].to_np(),
        atol=1e-6,
    )


def test_the_real_robot_comes_close_enough_to_furniture_to_reach_for_something(
    real_demonstration: Any, kitchen: World
) -> None:
    """
    It keeps further away from obstacles than the simulated one only while it searches.
    """
    mapper = real_demonstration.create_mapper(world=kitchen)
    mapper.location_identifier = "kitchen_1"
    find, pick_up = read_steps('find(object="milk")', 'pick_up(object="milk")')

    *_, search, _ = mapper.create_actions(step=find)
    picking_up, _ = mapper.create_actions(step=pick_up)
    candidates = EntityQueryLanguageGenerativeBackend().evaluate(expression=picking_up)

    assert search.obstacle_clearance == mapper.searching_clearance
    assert next(candidates, None) is not None


@pytest.mark.parametrize(
    ("location", "call"),
    [
        ("living_room_1", 'navigate(location="desk_1")'),
        ("living_room_1", 'navigate(person="person")'),
        ("living_room_1", 'find(object="cup")'),
        ("desk_1", 'find(object="cup")'),
        ("living_room_1", 'give(object="milk", person="operator")'),
        ("living_room_1", 'say(text="<greeting>")'),
    ],
)
def test_giskard_knows_everything_the_real_robot_is_told_to_do(
    real_demonstration: Any, mapper_for_the_real_robot: Any, location: str, call: str
) -> None:
    """
    Giskard runs in a process of its own: it cannot load the classes of the
    demonstration, nor call its functions.
    """
    mapper = mapper_for_the_real_robot
    mapper.location_identifier = location
    [step] = read_steps(call)

    actions = real_demonstration.add_sound(actions=mapper.create_actions(step=step))

    assert not [action for action in actions if isinstance(action, FunctionCall)]
    assert {type(action).__module__ for action in actions}.isdisjoint(
        {type(real_demonstration).__module__, type(mapper).__module__}
    )


@pytest.fixture
def executor_of_the_real_robot(
    real_demonstration: Any, mapper_for_the_real_robot: Any
) -> PlanExecutor:
    """
    What sends the actions of the real HSR to Giskard, without sending any.
    """
    return create_executor_of_the_real_robot(
        real_demonstration, world=mapper_for_the_real_robot.named_world.world
    )


def create_executor_of_the_real_robot(
    real_demonstration: Any, *, world: World
) -> PlanExecutor:
    """
    :param real_demonstration: The demonstration on the real HSR.
    :param world: The world to act in.
    :return: What would send its actions to Giskard.
    """
    return real_demonstration.executor_type(
        context=StatechartContext.with_extensions(
            world=world,
            extensions=real_demonstration.build_context_extensions(world=world),
        )
    )


def test_pumas_drives_the_real_robot_through_the_door(
    real_demonstration: Any,
    demonstration_outside: Any,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """
    It takes the place of the drive that follows the look at the door.
    """
    attempt_actions = MagicMock()
    monkeypatch.setattr(real_demonstration, "attempt_actions", attempt_actions)
    world = demonstration_outside.acquire_world()
    executor = create_executor_of_the_real_robot(real_demonstration, world=world)
    statechart = Statechart(context=executor.context)

    real_demonstration.enter_once_the_door_is_open(world=world)
    entering = attempt_actions.call_args_list[0].kwargs["actions"]
    statechart.add_node(node=Sequence(nodes=entering))
    executor.prepare(statechart=statechart)

    assert statechart.get_nodes_by_type(node_type=PassageClear)
    assert statechart.get_nodes_by_type(node_type=PumasNavigateAction)
    assert not statechart.get_nodes_by_type(node_type=NavigateAction)


def test_the_real_robot_localizes_itself_once_it_is_inside(
    real_demonstration: Any, kitchen: World, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    It does so before the first task, after a restart in a room as well.
    """
    attempt_actions = MagicMock()
    monkeypatch.setattr(real_demonstration, "attempt_actions", attempt_actions)

    real_demonstration.enter_once_the_door_is_open(world=kitchen)

    [localizing] = attempt_actions.call_args_list
    [action] = localizing.kwargs["actions"]
    assert isinstance(action, LocalizeAction)


@pytest.mark.parametrize(
    "call", ['navigate(location="desk_1")', 'navigate(person="person")']
)
def test_pumas_drives_the_real_robot_wherever_it_goes(
    executor_of_the_real_robot: PlanExecutor, mapper_for_the_real_robot: Any, call: str
) -> None:
    """
    Giskard alone would drive the HSR sideways and backwards from waypoint to waypoint.
    """
    executor = executor_of_the_real_robot
    mapper = mapper_for_the_real_robot
    mapper.location_identifier = "living_room_1"
    [step] = read_steps(call)
    statechart = Statechart(context=executor.context)
    statechart.add_node(node=Sequence(nodes=mapper.create_actions(step=step)))

    executor.prepare(statechart=statechart)

    assert statechart.get_nodes_by_type(node_type=PumasNavigateAction)
    assert not statechart.get_nodes_by_type(node_type=NavigateAction)
    assert not statechart.get_nodes_by_type(node_type=PathPlanningNavigateAction)


def test_pumas_drives_the_real_robot_from_surface_to_surface_of_a_search(
    executor_of_the_real_robot: PlanExecutor, mapper_for_the_real_robot: Any
) -> None:
    """
    Where the robot stands for a surface is chosen on this computer once the search gets
    there, and Giskard receives the drive there as Pumas carries it out.
    """
    executor = executor_of_the_real_robot
    mapper = mapper_for_the_real_robot
    stand_in_the_kitchen(mapper)
    [find] = read_steps('find(object="spoon")')
    actions = mapper.create_actions(step=find)
    statechart = Statechart(context=executor.context)
    statechart.add_node(node=Sequence(nodes=actions))
    executor.prepare(statechart=statechart)
    [search] = [action for action in actions if isinstance(action, SearchRoomAction)]
    [first_search, *_] = search.search_of_surface.values()
    [drive] = [node for node in first_search.nodes if isinstance(node, StatementNode)]

    is_chosen = drive.choose_child_with(chooser=executor.child_chooser)

    assert is_chosen
    chosen_types = {type(node) for node in drive.descendants}
    assert PumasNavigateAction in chosen_types
    assert PathPlanningNavigateAction not in chosen_types


def test_the_real_robot_points_its_hand_to_the_person_it_gives_something(
    mapper_for_the_real_robot: Any,
) -> None:
    """
    The hand holds the upright milk from the side.
    """
    mapper = mapper_for_the_real_robot
    hand = mapper.arm.end_effector
    mapper.held_object.root.parent_connection.origin = (
        HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            roll=math.pi / 2, reference_frame=hand.tool_frame
        )
    )
    [give] = read_steps('give(object="milk", person="operator")')

    actions = mapper.create_actions(step=give)

    [holding_out] = [
        action for action in actions if isinstance(action, MoveManipulatorAction)
    ]
    robot_V_approach = holding_out.goal_pose.to_coordinate_change() @ hand.approach_axis
    assert robot_V_approach.to_np()[:3] == pytest.approx([1, 0, 0], abs=1e-6)
    assert holding_out.goal_pose.reference_frame is mapper.robot.root


# %% speaking
def test_every_sentence_is_also_said_out_loud_on_this_computer(
    gpsr_demo: ModuleType,
) -> None:
    """
    The simulated robot itself only writes its sentences to the log.
    """
    speaker = MagicMock(spec=Speaker)
    demonstration = gpsr_demo.GpsrDemonstration(plan_model=None, speaker=speaker)
    parking, talking = ParkArmsAction(arms=[]), TalkAction(sentence="Hello.")

    first, second, saying = demonstration.add_sound(actions=[parking, talking])
    saying.function()

    assert (first, second) == (parking, talking)
    speaker.say.assert_called_once_with(text=talking.sentence)


# %% listening
def test_stored_sentences_end_when_the_listener_is_asked_to_stop(
    gpsr_demo: ModuleType,
) -> None:
    """
    Without a request to stop, every sentence is heard, in order.
    """
    speech = gpsr_demo.StoredSpeech(sentences=["Find the cup.", "Bring me the milk."])
    stop_requested = Event()

    everything = [heard.text for heard in speech.hear_utterances()]
    utterances = speech.hear_utterances(stop_requested=stop_requested)
    first = next(utterances)
    stop_requested.set()

    assert everything == speech.sentences
    assert first.text == speech.sentences[0]
    assert next(utterances, None) is None


# %% the dialog with the operator
def test_every_word_of_the_lists_is_understood_on_its_own(
    gpsr_demo: ModuleType,
) -> None:
    """
    A word added to one of the lists needs no other change.
    """
    assert all(gpsr_demo.is_agreement(answer=word) for word in gpsr_demo.AgreeingWord)
    assert all(
        gpsr_demo.is_agreement(answer=word) is False for word in gpsr_demo.RefusingWord
    )


@pytest.mark.parametrize(
    "answer",
    ["Yes.", "YES!", "  yep ", "Y-yes...", "OK, that is correct.", "Yes, yes."],
)
def test_an_answer_agrees_however_it_is_written(
    gpsr_demo: ModuleType, answer: str
) -> None:
    """
    The speech recognition adds capitals and punctuation of its own.
    """
    assert gpsr_demo.is_agreement(answer=answer) is True


@pytest.mark.parametrize(
    "answer",
    [
        "Nope.",
        "No, that is not correct.",
        "Yes, no, wait.",
        "Not right.",
        "That isn't right.",
        "That isn\N{RIGHT SINGLE QUOTATION MARK}t right.",
        "I didn't say that, okay?",
        "That wasn't correct.",
        "No, take the milk from the kitchen island and bring it to me.",
    ],
)
def test_a_word_that_refuses_outweighs_those_that_agree(
    gpsr_demo: ModuleType, answer: str
) -> None:
    """
    Asking once more costs less than carrying out the wrong task.
    """
    assert gpsr_demo.is_agreement(answer=answer) is False


@pytest.mark.parametrize(
    "answer",
    [
        "",
        "...",
        "Um.",
        "Thank you.",
        "I know.",
        "Nothing.",
        "The notebook.",
        "Yesterday.",
        "Take a cup from the desk.",
        "Take the cup on the right side of the desk.",
        "Take the cup on the right.",
    ],
)
def test_an_answer_that_is_neither_yes_nor_no_is_not_guessed(
    gpsr_demo: ModuleType, answer: str
) -> None:
    """
    Words that only contain a yes or a no do not count, and neither does a word that
    agrees within a longer sentence, which is rather the task said again.
    """
    assert gpsr_demo.is_agreement(answer=answer) is None


@dataclass(kw_only=True)
class RecordedConversation:
    """
    What the robot says and carries out while an operator speaks to it.
    """

    said: list[str] = field(default_factory=list)
    """
    What the robot said, in order.
    """

    performed: list[list[str]] = field(default_factory=list)
    """
    The instructions the robot carried out together, in order.
    """

    open_mute_counts: list[int] = field(default_factory=list)
    """
    How many mutes of the microphone were open whenever the robot spoke or acted.
    """


@pytest.fixture(scope="module")
def conversation_mapper(demonstration: Any, kitchen: World) -> Any:
    """
    One mapper for all conversations, in which the robot changes nothing.
    """
    return demonstration.create_mapper(world=kitchen)


@pytest.fixture
def converse(
    demonstration: Any,
    kitchen: World,
    conversation_mapper: Any,
    monkeypatch: pytest.MonkeyPatch,
) -> Callable[[Any], RecordedConversation]:
    """
    Runs the demonstration with what an operator says, without moving the robot.
    """

    def run(recognizer: Any) -> RecordedConversation:
        """
        :param recognizer: Hears the operator.
        :return: What the robot said and carried out.
        """
        conversation = RecordedConversation()
        microphone = recognizer.microphone

        def count_mutes() -> None:
            """
            Keep how many mutes are open.
            """
            conversation.open_mute_counts.append(
                microphone.begun_mute_count - microphone.ended_mute_count
            )

        def perform_step(*, step: PlanStep, mapper: Any) -> None:
            """
            Keep what the robot says.
            """
            if isinstance(step, SayStep):
                conversation.said.append(step.text)
                count_mutes()

        def perform_instructions(*, instructions: list[str], world: World) -> None:
            """
            Keep the instructions.
            """
            conversation.performed.append(instructions)
            count_mutes()

        monkeypatch.setattr(demonstration, "recognizer", recognizer)
        monkeypatch.setattr(
            demonstration, "create_mapper", lambda *, world: conversation_mapper
        )
        monkeypatch.setattr(demonstration, "perform_step", perform_step)
        monkeypatch.setattr(demonstration, "perform_instructions", perform_instructions)
        demonstration.perform_plan(world=kitchen)
        return conversation

    return run


def test_a_task_with_angle_brackets_is_repeated_without_them(
    gpsr_demo: ModuleType, converse: Callable[[Any], RecordedConversation]
) -> None:
    """
    Only placeholders of the plan language hold angle brackets.
    """
    conversation = converse(
        gpsr_demo.StoredSpeech(sentences=[">>Find the cup.", "Yes."])
    )

    repeated = gpsr_demo.DialogSentence.REPEAT_TASK.format(task="Find the cup.")
    assert repeated in conversation.said


def test_the_robot_acts_once_the_operator_agreed_to_every_task(
    gpsr_demo: ModuleType, converse: Callable[[Any], RecordedConversation]
) -> None:
    """
    A refused task is asked for again, and an answer that is neither is asked for again
    on its own.
    """
    sentence = gpsr_demo.DialogSentence
    position = gpsr_demo.TaskPosition

    conversation = converse(
        gpsr_demo.StoredSpeech(
            sentences=[
                *("Find the cup.", "Yep."),
                *("Bring me the silk.", "Nope.", "Bring me the milk.", "Correct."),
                *("Say the time.", "Well.", "Okay."),
            ]
        )
    )

    assert conversation.performed == [
        ["Find the cup.", "Bring me the milk.", "Say the time."]
    ]
    assert conversation.said == [
        sentence.OFFER_HELP,
        sentence.NEXT_TASK.format(position=position.FIRST),
        sentence.REPEAT_TASK.format(task="Find the cup."),
        sentence.NEXT_TASK.format(position=position.SECOND),
        sentence.REPEAT_TASK.format(task="Bring me the silk."),
        sentence.TASK_MISUNDERSTOOD,
        sentence.REPEAT_TASK.format(task="Bring me the milk."),
        sentence.NEXT_TASK.format(position=position.THIRD),
        sentence.REPEAT_TASK.format(task="Say the time."),
        sentence.ANSWER_MISUNDERSTOOD,
        sentence.PLANNING,
        sentence.OFFER_HELP,
        sentence.NEXT_TASK.format(position=position.FIRST),
    ]


@pytest.mark.parametrize(
    ("skipped_index", "skipping_name"),
    [(0, "SKIP_TASK"), (1, "SKIP_TASK"), (2, "SKIP_LAST_TASK")],
    ids=["first", "second", "last"],
)
def test_a_task_misunderstood_twice_is_skipped(
    gpsr_demo: ModuleType,
    converse: Callable[[Any], RecordedConversation],
    skipped_index: int,
    skipping_name: str,
) -> None:
    """
    The robot says so, goes on with the next task if there is one, and carries out the
    others.
    """
    sentence = gpsr_demo.DialogSentence
    positions = list(gpsr_demo.TaskPosition)
    tasks = ["Find the cup.", "Bring me the milk.", "Say the time."]
    speech = [[task, "Yes."] for task in tasks]
    speech[skipped_index] = ["Bring me the silk.", "No."] * 2

    conversation = converse(
        gpsr_demo.StoredSpeech(sentences=[said for part in speech for said in part])
    )

    tasks[skipped_index] = None
    skipping = sentence[skipping_name].format(position=positions[skipped_index])
    following = [
        sentence.NEXT_TASK.format(position=position)
        for position in positions[skipped_index + 1 :]
    ]
    assert conversation.performed == [tasks]
    assert (
        conversation.said[conversation.said.index(skipping) + 1]
        == ([*following, sentence.PLANNING][0])
    )


def test_the_robot_asks_again_if_it_understood_none_of_the_tasks(
    gpsr_demo: ModuleType, converse: Callable[[Any], RecordedConversation]
) -> None:
    """
    Skipping every task does not end the demonstration.
    """
    misunderstood = ["Bring me the silk.", "No."] * 2

    conversation = converse(
        gpsr_demo.StoredSpeech(
            sentences=[
                *misunderstood * len(gpsr_demo.TaskPosition),
                *("Find the cup.", "Yes."),
            ]
        )
    )

    assert conversation.performed[-1] == ["Find the cup."]


def test_an_unclear_answer_does_not_lose_the_task(
    gpsr_demo: ModuleType, converse: Callable[[Any], RecordedConversation]
) -> None:
    """
    The operator does not have to say the task again, only yes or no.
    """
    conversation = converse(
        gpsr_demo.StoredSpeech(sentences=["Bring me the milk.", "Um.", "Yes."])
    )

    assert conversation.performed == [["Bring me the milk."]]
    assert conversation.said.count(gpsr_demo.DialogSentence.ANSWER_MISUNDERSTOOD) == 1


def test_a_task_is_skipped_if_no_answer_to_it_is_clear(
    gpsr_demo: ModuleType, converse: Callable[[Any], RecordedConversation]
) -> None:
    """
    An operator who never says yes or no does not keep the robot asking for ever.
    """
    unclear = ["Bring me the milk.", "Um.", "Well."]

    conversation = converse(
        gpsr_demo.StoredSpeech(sentences=[*unclear, *unclear, "Find the cup.", "Yes."])
    )

    assert conversation.performed == [[None, "Find the cup."]]


@pytest.mark.parametrize("no_task", ["Yes.", "Okay.", "No.", "Yes, correct.", "..."])
def test_a_yes_or_a_no_is_no_task(
    gpsr_demo: ModuleType,
    converse: Callable[[Any], RecordedConversation],
    no_task: str,
) -> None:
    """
    An operator who agrees twice does not give the robot "Yes." as the next task.
    """
    conversation = converse(
        gpsr_demo.StoredSpeech(
            sentences=["Find the cup.", "Yes.", no_task, "Bring me the milk.", "Yes."]
        )
    )

    assert conversation.performed == [["Find the cup.", "Bring me the milk."]]
    assert conversation.said.count(gpsr_demo.DialogSentence.TASK_MISUNDERSTOOD) == 1


@pytest.mark.parametrize(
    "sentences", [[], ["Find the cup."], ["Find the cup.", "No."], ["Um."]]
)
def test_a_task_nobody_agreed_to_is_not_carried_out(
    gpsr_demo: ModuleType,
    converse: Callable[[Any], RecordedConversation],
    sentences: list[str],
) -> None:
    """
    The operator falls silent before the robot understood anything.
    """
    conversation = converse(gpsr_demo.StoredSpeech(sentences=sentences))

    assert conversation.performed == []


def test_the_robot_does_not_hear_itself(
    gpsr_demo: ModuleType, converse: Callable[[Any], RecordedConversation]
) -> None:
    """
    The microphone is muted while the robot speaks and acts, and open again at the end.
    """
    recognizer = gpsr_demo.StoredSpeech.from_tasks(tasks=["Find the cup."])

    conversation = converse(recognizer)

    assert set(conversation.open_mute_counts) == {1}
    assert (
        recognizer.microphone.begun_mute_count == recognizer.microphone.ended_mute_count
    )


def test_stored_tasks_are_carried_out_together_up_to_the_number_asked_for(
    gpsr_demo: ModuleType, converse: Callable[[Any], RecordedConversation]
) -> None:
    """
    The robot does not wait for further tasks once nobody speaks any more.
    """
    tasks = list(gpsr_demo.ExampleInstruction)
    together = len(gpsr_demo.TaskPosition)

    conversation = converse(gpsr_demo.StoredSpeech.from_tasks(tasks=tasks))

    assert conversation.performed == [tasks[:together], tasks[together:]]


# %% starting it
def start_with(*arguments: str, gpsr_demo: ModuleType) -> dict[str, Any]:
    """
    :param arguments: What is written on the command line.
    :param gpsr_demo: The script to start.
    :return: What the simulated demonstration is created with.
    """
    demonstration_type = MagicMock()
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(sys, "argv", ["demo.py", *arguments])
        patch.setattr(gpsr_demo, "GpsrDemonstration", demonstration_type)
        gpsr_demo.main(create_demonstration=gpsr_demo.create_simulated_demonstration)
    return demonstration_type.call_args.kwargs


def test_the_microphone_is_heard_if_it_is_asked_for(gpsr_demo: ModuleType) -> None:
    """
    The operator says what the robot should do.
    """
    recognizer = start_with(
        gpsr_demo.CommandLineOption.MICROPHONE, gpsr_demo=gpsr_demo
    )["recognizer"]

    assert type(recognizer) is SpeechRecognizer


def test_the_examples_are_asked_for_unless_instructions_are_written(
    gpsr_demo: ModuleType,
) -> None:
    """
    The robot has something to do whenever the demonstration is started.
    """
    written = ["Find the cup.", "Go to the desk."]
    examples = list(gpsr_demo.ExampleInstruction)

    for arguments, tasks in (
        (written, written),
        ([], examples),
    ):
        recognizer = start_with(*arguments, gpsr_demo=gpsr_demo)["recognizer"]
        expected = gpsr_demo.StoredSpeech.from_tasks(tasks=tasks)
        assert recognizer.sentences == expected.sentences


def test_the_windows_are_shown_unless_left_out(gpsr_demo: ModuleType) -> None:
    """
    Whoever starts the demonstration sees the robot and what RoboKudo sees.
    """
    shown = start_with(gpsr_demo=gpsr_demo)
    hidden = start_with(
        gpsr_demo.CommandLineOption.WITHOUT_WINDOWS, gpsr_demo=gpsr_demo
    )

    assert not shown["headless"]
    assert hidden["headless"]


@pytest.fixture
def simulated_hsrb() -> Iterator[tuple[HSRB, MujocoSim]]:
    """
    An HSRB on an empty floor, performing in a stepped MuJoCo simulation.
    """
    world = World()
    with world.modify_world():
        world.add_kinematic_structure_entity(
            kinematic_structure_entity=Body(name=PrefixedName(name="floor"))
        )
    hsrb = RobotSpecification(semantic_annotation_type=HSRB).spawn(world=world)
    simulation = MujocoSim(world=world, headless=True)
    simulation.start_stepped_simulation()
    yield hsrb, simulation
    simulation.stop_simulation()


def test_a_long_squeeze_does_not_delay_letting_go(
    gpsr_demo: ModuleType, simulated_hsrb: tuple[HSRB, MujocoSim]
) -> None:
    """
    The motor of the hand is sent no further past what stops it than it pulls with all
    its force, however long the fingers have been squeezing.
    """
    robot, simulation = simulated_hsrb
    demonstration = gpsr_demo.GpsrDemonstration(plan_model=None)
    demonstration.simulation = simulation
    motor = robot.all_arms[0].end_effector.finger_connections[0]
    [servo] = [
        actuator
        for actuator in simulation.world.actuators
        if motor.raw_dof in actuator.dofs
    ]
    for _ in range(5):
        motor.position -= 1.0
        simulation.step_simulation(duration=timedelta(seconds=0.1))

    demonstration.limit_servo_commands()

    set_points = simulation.synchronizer.servo_commands.position_set_points
    furthest = servo.gains.torque_limit / servo.gains.stiffness
    assert motor.position - set_points[motor.raw_dof.id] == pytest.approx(furthest)


def test_the_simulated_robot_is_in_physics_and_the_real_one_is_not(
    gpsr_demo: ModuleType, real_demonstration: Any
) -> None:
    """
    The simulation is only started for the robot that needs it.
    """
    in_simulation = gpsr_demo.GpsrDemonstration(plan_model=None)
    settings = start_with(gpsr_demo=gpsr_demo)

    assert in_simulation.executor_type is gpsr_demo.ForwardDrivingPlanExecutor
    assert isinstance(settings["simulated_perception"], RoboKudoSimulatedPerception)
    assert real_demonstration.simulated_perception is None


if __name__ == "__main__":
    sys.exit(pytest.main([__file__]))
