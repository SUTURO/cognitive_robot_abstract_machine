"""
Turning the steps of a plan into what an HSR does.
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass
from datetime import datetime

import pytest
from coraplex.locations.base import Location
from coraplex.perception import RoboKudoQuery, RoboKudoQueryTask
from coraplex.robot_plans.actions.composite.facing import FaceAndLookAtAction
from coraplex.robot_plans.actions.composite.searching import (
    SearchRoomAction,
    SearchSurfaceAction,
)
from coraplex.robot_plans.actions.composite.transporting import (
    MoveAndOpenAction,
    MoveAndPickUpAction,
    MoveAndPlaceAction,
)
from coraplex.robot_plans.actions.core.container import CloseAction
from coraplex.robot_plans.actions.core.misc import DetectAction
from coraplex.robot_plans.actions.core.navigation import (
    FaceAtAction,
    GetReadyToDriveAction,
    LookAtAction,
    NavigateAction,
    PathPlanningNavigateAction,
)
from coraplex.robot_plans.actions.core.placing import ForwardReachingPlaceAction
from coraplex.robot_plans.actions.core.robot_body import ParkArmsAction
from coraplex.robot_plans.actions.core.speech import TalkAction
from cramph.composites import Sequence
from cramph.node import StatechartNode
from cramspeech.execution.introduction import RobotIntroduction
from cramspeech.execution.named_world import NamedWorld
from cramspeech.execution.people import LookingHeight, PersonActivity
from cramspeech.execution.step_mapper import (
    PlacementsInTurn,
    PlacingSpot,
    StepMapper,
)
from cramspeech.planning_core.plan_language import PlanStep, SayToken
from krrood.entity_query_language.backends import (
    EntityQueryLanguageGenerativeBackend,
)
from krrood.entity_query_language.query.match import Match
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Pose3Dimensional,
)
from krrood_spatial_math.spatial_types_2_dimensional import (
    Point2Dimensional,
    Pose2Dimensional,
)
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Fridge,
    Human,
    Milk,
    ShelfLayer,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.geometry import Scale
from typing_extensions import TYPE_CHECKING, Iterator

from ...plan_running import context_of, robot_extensions, run_plan

if TYPE_CHECKING:
    from robokudo_msgs.msg import ObjectDesignator


# %% mappers
def create_mapper(*, world: World) -> StepMapper:
    """
    :param world: A home with an HSR.
    :return: A mapper for the next command of the operator.
    """
    [robot] = world.get_semantic_annotations_by_type(semantic_annotation_type=HSRB)
    return StepMapper(
        context=context_of(robot_extensions(robot)),
        operator=world.get_semantic_annotation_by_name(name="operator"),
        introduction=RobotIntroduction(
            greeting="Hello.",
            about_myself="I am an HSR.",
            team_name="We are a team.",
            team_country="We are from here.",
            team_affiliation="We are a university.",
        ),
    )


@pytest.fixture
def mapper(home_copy: World) -> StepMapper:
    """
    A mapper for a robot with an empty hand.
    """
    return create_mapper(world=home_copy)


@pytest.fixture
def holding_mapper(home_copy: World) -> StepMapper:
    """
    A mapper for a robot with the milk in its hand.
    """
    [robot] = home_copy.get_semantic_annotations_by_type(semantic_annotation_type=HSRB)
    [milk] = home_copy.get_semantic_annotations_by_type(semantic_annotation_type=Milk)
    tool_frame = robot.all_arms[0].end_effector.tool_frame
    with home_copy.modify_world():
        home_copy.move_branch(branch_root=milk.root, new_parent=tool_frame)
    milk.root.parent_connection.origin = HomogeneousTransformationMatrix3Dimensional(
        reference_frame=tool_frame
    )
    return create_mapper(world=home_copy)


def map_call(
    mapper: StepMapper, call: str, *, location: str | None = None
) -> list[StatechartNode | Match] | SayToken:
    """
    :param mapper: The mapper of the command.
    :param call: The next call of the command.
    :param location: The room or place the step before it was about, if any.
    :return: What the step becomes.
    """
    if location is not None:
        mapper.location_identifier = location
    step = PlanStep.read_call(line=call)
    assert isinstance(step, PlanStep)
    return mapper.create_actions(step=step)


def describe_actions(actions: list[StatechartNode]) -> list[type[StatechartNode]]:
    """
    :param actions: The actions of a step.
    :return: Their types, for an action left open the type it becomes.
    """
    return [
        action._type_ if isinstance(action, Match) else type(action)
        for action in actions
    ]


# %% what people do
@pytest.mark.parametrize(
    ("words", "expected_activity"),
    [
        ("person", PersonActivity.ANY),
        ("people", PersonActivity.ANY),
        ("waving persons", PersonActivity.WAVING),
        ("sitting person", PersonActivity.SITTING),
        ("Standing person", PersonActivity.STANDING),
        ("lying persons", PersonActivity.LYING),
        ("persons raising their left arm", PersonActivity.RAISING_LEFT_ARM),
        ("person raising their right arm", PersonActivity.RAISING_RIGHT_ARM),
        ("person pointing to the left", PersonActivity.POINTING_LEFT),
        ("persons pointing to the right", PersonActivity.POINTING_RIGHT),
    ],
)
def test_activity_is_read_from_the_words_of_a_plan(
    words: str, expected_activity: PersonActivity
) -> None:
    """
    In the singular as well as in the plural.
    """
    assert PersonActivity.from_words(words=words) is expected_activity


@pytest.mark.parametrize(
    "words", ["Robin", "tall person", "person wearing a blue shirt"]
)
def test_what_robokudo_does_not_recognize_is_no_activity(words: str) -> None:
    """
    RoboKudo would answer with everybody it sees.
    """
    assert PersonActivity.from_words(words=words) is None


@pytest.mark.parametrize(
    ("activity", "expected_attributes"),
    [
        (PersonActivity.ANY, []),
        (PersonActivity.LYING, []),
        (PersonActivity.SITTING, [PersonActivity.SITTING]),
    ],
)
def test_robokudo_is_asked_for_what_people_do(
    activity: PersonActivity, expected_attributes: list[PersonActivity]
) -> None:
    """
    For everybody, or only for those who do something it finds more surely that way.
    """
    query = activity.to_query()

    everybody = RoboKudoQuery.from_semantic_annotation(semantic_annotation=Human)
    assert query.object_type == everybody.object_type
    assert query.attributes == expected_attributes


# %% people the camera sees
@pytest.fixture
def looking_mapper(mapper: StepMapper) -> StepMapper:
    """
    A mapper for a robot that asks RoboKudo for people, in the room of the guest.
    """
    mapper.asks_robokudo_for_people = True
    return mapper


def create_designator(
    *,
    person: Human,
    number: str = "1",
    offset: float = 0.0,
    posture: str = "Standing",
    gestures: tuple[str, ...] = (),
) -> ObjectDesignator:
    """
    :param person: The person of the world RoboKudo sees.
    :param number: What the belief state of RoboKudo calls them.
    :param offset: How far beside them it sees them, in meters.
    :param posture: The posture it recognizes.
    :param gestures: The gestures it recognizes.
    :return: One person of an answer of RoboKudo.
    """
    messages = pytest.importorskip("robokudo_msgs.msg")
    geometry = pytest.importorskip("geometry_msgs.msg")
    pose = geometry.PoseStamped()
    pose.header.frame_id = str(person._world.root.name)
    pose.pose.position.x = float(person.root.global_pose.x) + offset
    pose.pose.position.y = float(person.root.global_pose.y)
    pose.pose.orientation.w = 1.0
    return messages.ObjectDesignator(
        type="human",
        uid=number,
        attribute=[posture],
        description=list(gestures),
        pose=[pose],
    )


@pytest.fixture
def guest(looking_mapper: StepMapper) -> Human:
    """
    The person in the room of the robot.
    """
    return looking_mapper.context.world.get_semantic_annotation_by_name(name="guest")


@pytest.mark.parametrize(
    ("call", "expected_activity"),
    [
        ('find(person="waving person")', PersonActivity.WAVING),
        ('count(person="standing persons")', PersonActivity.STANDING),
        ('find_out(person="person", feature="pose")', PersonActivity.ANY),
        ('find_out(person="person", feature="gesture")', PersonActivity.ANY),
    ],
)
def test_robokudo_is_asked_for_the_people_a_step_describes(
    looking_mapper: StepMapper, call: str, expected_activity: PersonActivity
) -> None:
    """
    Before the step becomes actions, which depend on what the camera sees.
    """
    query = looking_mapper.create_person_query(step=PlanStep.read_call(line=call))

    assert query == expected_activity.to_query()


@pytest.mark.parametrize(
    "call",
    [
        'find(person="person")',
        'find(person="guest")',
        'count(person="tall persons")',
        'find_out(person="person", feature="name")',
        'find_out(person="Nobody", feature="pose")',
        'navigate(location="kitchen_1")',
    ],
)
def test_robokudo_is_not_asked_without_need_or_words_for_it(
    looking_mapper: StepMapper, call: str
) -> None:
    """
    The world knows where its people are, and RoboKudo not what everything means.
    """
    step = PlanStep.read_call(line=call)

    assert looking_mapper.create_person_query(step=step) is None


@pytest.mark.parametrize(
    "call",
    ['count(person="standing persons")', 'find_out(person="person", feature="pose")'],
)
def test_robot_without_robokudo_asks_nothing_and_cannot_answer(
    mapper: StepMapper, call: str
) -> None:
    """
    The world does not say what its people do.
    """
    assert mapper.create_person_query(step=PlanStep.read_call(line=call)) is None
    assert map_call(mapper, call) is SayToken.CANNOT_DO


@pytest.mark.parametrize(
    ("call", "expected_height"),
    [
        ('find(person="waving person")', LookingHeight.HANDS),
        ('count(person="standing persons")', LookingHeight.BODY),
        ('count(person="sitting persons")', LookingHeight.LEGS),
        ('find_out(person="person", feature="gesture")', LookingHeight.HANDS),
        ('find_out(person="person", feature="pose")', LookingHeight.BODY),
    ],
)
def test_robot_looks_where_robokudo_recognizes_what_people_do(
    looking_mapper: StepMapper, call: str, expected_height: LookingHeight
) -> None:
    """
    Not all of a person close to the robot fits into one picture.
    """
    *_, look = looking_mapper.create_look_at_people(step=PlanStep.read_call(line=call))

    assert float(look.look_target.z) == pytest.approx(expected_height)


@pytest.mark.parametrize("location", ["living_room_1", "coffee_table_1"])
def test_robot_steps_back_to_see_the_people_around_a_place(
    looking_mapper: StepMapper, location: str
) -> None:
    """
    From its middle or right in front of it the camera sees hardly anybody there.
    """
    looking_mapper.location_identifier = location
    step = PlanStep.read_call(line='count(person="standing persons")')

    *_, drive, look = looking_mapper.create_look_at_people(step=step)

    *_, closest_drive = looking_mapper.create_drive_to_location(identifier=location)
    middle = looking_mapper.find_location_middle(identifier=location)
    goal = drive.planar_goal_pose
    closest_goal = closest_drive.planar_goal_pose
    distance = math.hypot(float(goal.x - middle.x), float(goal.y - middle.y))
    assert isinstance(look, LookAtAction)
    assert float(goal.yaw) == pytest.approx(
        math.atan2(float(middle.y - goal.y), float(middle.x - goal.x))
    )
    assert distance > 1.0 + math.hypot(
        float(closest_goal.x - middle.x), float(closest_goal.y - middle.y)
    )


def test_robot_that_steps_back_stays_away_from_the_edge_of_the_floor(
    looking_mapper: StepMapper,
) -> None:
    """
    A drive ends a little beside its goal and cannot start off the floor.
    """
    step = PlanStep.read_call(line='count(person="standing persons")')
    looking_mapper.location_identifier = "living_room_1"

    *_, drive, _ = looking_mapper.create_look_at_people(step=step)

    goal = drive.planar_goal_pose
    room = looking_mapper.named_world.get_room(identifier="living_room_1")
    floor = room.floor.bounding_box_collection_in_frame(
        reference_frame=looking_mapper.context.world.root
    ).bounding_box()
    margins = [
        float(goal.x) - float(floor.min_x),
        float(floor.max_x) - float(goal.x),
        float(goal.y) - float(floor.min_y),
        float(floor.max_y) - float(goal.y),
    ]
    assert min(margins) >= 0.1


@pytest.mark.parametrize(
    ("numbers", "expected_count"), [((), 0), (("1", "2"), 2), (("1", "1"), 1)]
)
def test_people_in_the_picture_are_counted_by_their_numbers(
    looking_mapper: StepMapper,
    guest: Human,
    numbers: tuple[str, ...],
    expected_count: int,
) -> None:
    """
    The belief state of RoboKudo gives everybody one number.
    """
    call = 'count(person="standing persons")'
    looking_mapper.remember_people(
        step=PlanStep.read_call(line=call),
        designators=[
            create_designator(person=guest, number=number) for number in numbers
        ],
    )

    map_call(looking_mapper, call)

    assert looking_mapper.last_answer == str(expected_count)


def test_only_those_who_lie_are_counted_as_lying(
    looking_mapper: StepMapper, guest: Human
) -> None:
    """
    RoboKudo is asked for everybody then.
    """
    call = 'count(person="lying persons")'
    looking_mapper.remember_people(
        step=PlanStep.read_call(line=call),
        designators=[
            create_designator(person=guest, number="1", posture="Lying"),
            create_designator(person=guest, number="2", posture="Standing"),
        ],
    )

    map_call(looking_mapper, call)

    assert looking_mapper.last_answer == "1"


@pytest.mark.parametrize("location", ["living_room_1", "coffee_table_1"])
def test_robot_turns_to_the_person_closest_to_the_place(
    looking_mapper: StepMapper, guest: Human, location: str
) -> None:
    """
    It stays where it is, since RoboKudo tells the direction better than the distance.
    """
    looking_mapper.location_identifier = location
    middle = looking_mapper.find_location_middle(identifier=location)
    people = [
        create_designator(person=guest, number="1"),
        create_designator(person=guest, number="2"),
    ]
    for person, offset in zip(people, (1.5, 0.5)):
        person.pose[0].pose.position.x = float(middle.x) + offset
        person.pose[0].pose.position.y = float(middle.y)
    call = 'find(person="waving person")'
    looking_mapper.remember_people(
        step=PlanStep.read_call(line=call), designators=people
    )

    [turn] = map_call(looking_mapper, call)

    assert isinstance(turn, FaceAtAction)
    assert (float(turn.look_target.x), float(turn.look_target.y)) == pytest.approx(
        (float(middle.x) + 0.5, float(middle.y))
    )


@pytest.mark.parametrize(
    ("call", "share_of_tolerance", "expected_count"),
    [
        ('find(person="standing person")', 0.5, 0),
        ('find(person="standing person")', 1.5, 1),
        ('count(person="standing persons")', 0.5, 1),
    ],
)
def test_operator_is_counted_but_not_found_as_somebody_else(
    looking_mapper: StepMapper,
    call: str,
    share_of_tolerance: float,
    expected_count: int,
) -> None:
    """
    RoboKudo does not say who somebody is, so it depends on how close to the operator it
    sees them.
    """
    step = PlanStep.read_call(line=call)

    looking_mapper.remember_people(
        step=step,
        designators=[
            create_designator(
                person=looking_mapper.operator,
                offset=share_of_tolerance * looking_mapper.person_tolerance,
            )
        ],
    )

    assert len(looking_mapper.seen_people[step.person]) == expected_count


def test_people_are_located_in_the_world_wherever_robokudo_measures_from(
    looking_mapper: StepMapper, guest: Human
) -> None:
    """
    RoboKudo stamps its answers with a frame of its own.
    """
    world = looking_mapper.context.world
    designator = create_designator(person=guest)
    [pose] = designator.pose
    pose.header.frame_id = str(guest.root.name)
    pose.pose.position.x = pose.pose.position.y = 0.0

    seen_at = looking_mapper.locate_person(designator=designator)

    assert seen_at.reference_frame is world.root
    assert (float(seen_at.x), float(seen_at.y)) == pytest.approx(
        (float(guest.root.global_pose.x), float(guest.root.global_pose.y))
    )


def test_somebody_the_camera_does_not_see_is_not_found(
    looking_mapper: StepMapper,
) -> None:
    """
    The robot takes nobody else for them.
    """
    call = 'find(person="waving person")'
    looking_mapper.remember_people(step=PlanStep.read_call(line=call), designators=[])

    assert map_call(looking_mapper, call) is SayToken.NOT_FOUND


@pytest.mark.parametrize(
    ("feature", "expected_answer"),
    [("pose", "sitting"), ("gesture", "raising left arm and waving")],
)
def test_robot_finds_out_what_the_person_in_front_does(
    looking_mapper: StepMapper, guest: Human, feature: str, expected_answer: str
) -> None:
    """
    Of two people in the picture it is the one closer to where the person stands.
    """
    call = f'find_out(person="person", feature="{feature}")'

    looking_mapper.remember_people(
        step=PlanStep.read_call(line=call),
        designators=[
            create_designator(person=guest, offset=1.2, gestures=("No gesture",)),
            create_designator(
                person=guest,
                offset=0.5,
                posture="Sitting",
                gestures=("raising left arm", "waving"),
            ),
        ],
    )

    assert describe_actions(map_call(looking_mapper, call)) == [ParkArmsAction]
    assert looking_mapper.last_answer == expected_answer


def test_robot_does_not_describe_somebody_who_stands_elsewhere(
    looking_mapper: StepMapper, guest: Human
) -> None:
    """
    They are somebody else, even if nobody closer is in the picture.
    """
    call = 'find_out(person="person", feature="pose")'

    looking_mapper.remember_people(
        step=PlanStep.read_call(line=call),
        designators=[
            create_designator(
                person=guest, offset=1.5 * looking_mapper.person_tolerance
            )
        ],
    )

    assert map_call(looking_mapper, call) is SayToken.NOT_FOUND


def test_nothing_is_found_out_about_a_person_the_camera_does_not_see(
    looking_mapper: StepMapper, guest: Human
) -> None:
    """
    The robot does not repeat what it found out about somebody before.
    """
    call = 'find_out(person="person", feature="pose")'
    step = PlanStep.read_call(line=call)
    looking_mapper.remember_people(
        step=step, designators=[create_designator(person=guest)]
    )

    looking_mapper.remember_people(step=step, designators=[])

    assert map_call(looking_mapper, call) is SayToken.NOT_FOUND


@pytest.mark.parametrize(
    ("call_in_between", "next_call"),
    [
        (
            'find_out(person="guest", feature="gesture")',
            'find_out(person="Nobody", feature="pose")',
        ),
        (
            'navigate(location="bedroom_1")',
            'find_out(person="guest", feature="pose")',
        ),
        ('navigate(location="bedroom_1")', 'find(person="waving person")'),
        ('navigate(person="operator")', 'find_out(person="guest", feature="pose")'),
        ('navigate(person="operator")', 'find(person="waving person")'),
    ],
)
def test_what_was_seen_is_not_told_of_anybody_else(
    looking_mapper: StepMapper, guest: Human, call_in_between: str, next_call: str
) -> None:
    """
    Neither of another person nor of whoever is at the next place.
    """
    for call in (
        'find(person="waving person")',
        'find_out(person="guest", feature="pose")',
    ):
        looking_mapper.remember_people(
            step=PlanStep.read_call(line=call),
            designators=[create_designator(person=guest)],
        )
    map_call(looking_mapper, call_in_between)

    assert map_call(looking_mapper, next_call) is SayToken.NOT_FOUND


def test_robokudo_is_asked_for_anybody_if_the_world_knows_nobody(
    looking_mapper: StepMapper, guest: Human
) -> None:
    """
    A person the world does not hold may still be there.
    """
    world = looking_mapper.context.world
    with world.modify_world():
        world.remove_semantic_annotation(semantic_annotation=guest)

    query = looking_mapper.create_person_query(
        step=PlanStep.read_call(line='find(person="person")')
    )

    assert query == PersonActivity.ANY.to_query()


def test_robot_finds_out_what_a_person_only_the_camera_knows_does(
    looking_mapper: StepMapper, guest: Human
) -> None:
    """
    It looks at them where it saw them, since the world does not hold everybody.
    """
    guest_position = guest.root.global_pose.position
    seen_guest = create_designator(person=guest, posture="Sitting")
    world = looking_mapper.context.world
    with world.modify_world():
        world.remove_semantic_annotation(semantic_annotation=guest)
    looking_mapper.remember_people(
        step=PlanStep.read_call(line='find(person="person")'), designators=[seen_guest]
    )
    call = 'find_out(person="person", feature="pose")'
    step = PlanStep.read_call(line=call)

    query = looking_mapper.create_person_query(step=step)
    *_, look = looking_mapper.create_look_at_people(step=step)
    looking_mapper.remember_people(step=step, designators=[seen_guest])
    map_call(looking_mapper, call)

    assert query == PersonActivity.ANY.to_query()
    assert (float(look.look_target.x), float(look.look_target.y)) == pytest.approx(
        (float(guest_position.x), float(guest_position.y))
    )
    assert looking_mapper.last_answer == "sitting"


# %% driving
def test_robot_drives_to_the_furniture_a_plan_names(mapper: StepMapper) -> None:
    """
    The next step is about that furniture.
    """
    *_, drive = map_call(mapper, 'navigate(location="coffee_table_1")')

    table = mapper.named_world.locations["coffee_table_1"]
    room = mapper.named_world.get_room(identifier="coffee_table_1")
    goal = drive.planar_goal_pose
    middle = (
        table.bounding_box_collection_in_frame(
            reference_frame=mapper.context.world.root
        )
        .bounding_box()
        .center
    )
    free_space = room.floor.navigable_space(robot=mapper.robot, margin=mapper.clearance)
    assert free_space.is_free(point=goal.position)
    assert float(goal.yaw) == pytest.approx(
        math.atan2(float(middle.y - goal.y), float(middle.x - goal.x))
    )
    assert drive.obstacle_clearance == mapper.clearance
    assert mapper.location_identifier == "coffee_table_1"


# %% people
def locate_from(person: Human, *, pose: Pose2Dimensional) -> list[float]:
    """
    :param person: A person.
    :param pose: A pose on the floor.
    :return: How far in front of and beside the person the pose is, and which part of
        its heading points the way the person looks, so -1 if it faces them.
    """
    person_T_pose = person._world.transform(
        spatial_object=pose.pose.to_coordinate_change(), target_frame=person.root
    ).to_np()
    return [person_T_pose[0, 3], person_T_pose[1, 3], person_T_pose[0, 0]]


@pytest.mark.parametrize(
    ("call", "expected_person", "expected_room"),
    [
        ('find(person="person")', "guest", "living_room_1"),
        ('navigate(person="Guest")', "guest", "living_room_1"),
        ('navigate(person="operator")', "operator", "kitchen_1"),
    ],
)
def test_robot_drives_to_the_front_of_a_person(
    mapper: StepMapper, call: str, expected_person: str, expected_room: str
) -> None:
    """
    It knows people by name wherever they are, and anybody in the room it is in.
    """
    *_, drive, turn = map_call(mapper, call)

    person = mapper.context.world.get_semantic_annotation_by_name(name=expected_person)
    assert locate_from(person, pose=drive.planar_goal_pose) == pytest.approx(
        [mapper.viewing_distances[0], 0, -1]
    )
    assert turn.look_target.reference_frame is person.root
    assert mapper.location_identifier == expected_room


def test_first_distance_with_space_in_front_of_a_person_is_taken(
    mapper: StepMapper,
) -> None:
    """
    At 20 m the robot would stand outside the house.
    """
    mapper.viewing_distances = (20.0, 1.5)

    *_, drive, _ = map_call(mapper, 'navigate(person="Guest")')

    guest = mapper.context.world.get_semantic_annotation_by_name(name="guest")
    assert locate_from(guest, pose=drive.planar_goal_pose) == pytest.approx(
        [mapper.viewing_distances[1], 0, -1]
    )


@pytest.mark.parametrize(
    ("room", "words"),
    [
        ("kitchen_1", "person"),
        ("bedroom_1", "person"),
        ("living_room_1", "waving person"),
    ],
)
def test_nobody_is_found_where_only_the_operator_or_somebody_unknown_is(
    mapper: StepMapper, room: str, words: str
) -> None:
    """
    The operator is alone in the kitchen, and the robot sees no gestures.
    """
    outcome = map_call(mapper, f'find(person="{words}")', location=room)

    assert outcome is SayToken.NOT_FOUND


def test_robot_does_not_drive_to_a_person_who_faces_a_wall(mapper: StepMapper) -> None:
    """
    There is no space in front of them, and the robot stays in its room.
    """
    mapper.operator.root.parent_connection.origin = (
        HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=0.4, y=-0.9, z=0.9, yaw=3.14, reference_frame=mapper.context.world.root
        )
    )

    outcome = map_call(mapper, 'navigate(person="operator")')

    assert outcome is SayToken.CANNOT_DO
    assert mapper.location_identifier == "living_room_1"


@pytest.mark.parametrize(
    ("asks_robokudo", "call", "is_asked"),
    [
        (True, 'find(person="guest")', True),
        (True, 'give(object="milk", person="guest")', False),
        (False, 'find(person="guest")', False),
    ],
)
def test_robokudo_is_asked_whether_the_person_is_there(
    holding_mapper: StepMapper, asks_robokudo: bool, call: str, is_asked: bool
) -> None:
    """
    A person who is given something was seen before.
    """
    holding_mapper.asks_robokudo_for_people = asks_robokudo

    actions = map_call(holding_mapper, call)

    queries = [
        action.query for action in actions if isinstance(action, RoboKudoQueryTask)
    ]
    query = RoboKudoQuery.from_semantic_annotation(semantic_annotation=Human)
    assert queries == [query] * is_asked


# %% looking for objects
@pytest.mark.parametrize(
    ("location", "expected_search"),
    [("counter_top_1", SearchSurfaceAction), ("kitchen_1", SearchRoomAction)],
)
def test_whole_room_is_searched_unless_the_plan_names_furniture(
    mapper: StepMapper, location: str, expected_search: type[StatechartNode]
) -> None:
    """
    Either way, the robot says where it found the milk.
    """
    camera = mapper.robot.get_default_camera()
    mapper.camera = camera

    *_, search, talk = map_call(mapper, 'find(object="milk")', location=location)

    assert isinstance(search, expected_search)
    assert (search.object_type, search.camera) == (Milk, camera)
    assert talk.sentence == "I found the milk on the counter top."
    assert mapper.location_identifier == "counter_top_1"


def test_only_what_is_seen_in_the_room_counts(mapper: StepMapper) -> None:
    """
    The camera may see another milk through the door.
    """
    kitchen = mapper.named_world.locations["kitchen_1"]

    *_, search_of_room, _ = map_call(
        mapper, 'find(object="milk")', location="kitchen_1"
    )
    *_, search_of_surface, _ = map_call(mapper, 'find(object="milk")')

    assert search_of_room.detects_only_in_room
    assert search_of_surface.detection_room is kitchen


def test_object_is_not_found_where_it_is_not(mapper: StepMapper) -> None:
    """
    The milk is in the kitchen and not on the desk.
    """
    outcome = map_call(mapper, 'find(object="milk")', location="desk_1")

    assert outcome is SayToken.NOT_FOUND


def open_refrigerator(world: World) -> None:
    """
    :param world: A home, in which the door of the refrigerator then stands open.
    """
    [refrigerator] = world.get_semantic_annotations_by_type(
        semantic_annotation_type=Fridge
    )
    [door] = refrigerator.doors
    door.movable_joint.position = door.movable_joint.dof.limits.upper.position


@pytest.mark.parametrize(
    ("is_open", "expected_approach"),
    [
        (False, [MoveAndOpenAction, ParkArmsAction]),
        (True, [GetReadyToDriveAction, ParkArmsAction, PathPlanningNavigateAction]),
    ],
)
def test_robot_opens_furniture_to_look_inside(
    mapper: StepMapper, is_open: bool, expected_approach: list[type[StatechartNode]]
) -> None:
    """
    After it opened the refrigerator, the robot stands in front of it already.
    """
    if is_open:
        open_refrigerator(mapper.context.world)

    actions = map_call(mapper, 'find(object="apple")', location="kitchen_1")

    assert describe_actions(actions) == [
        *expected_approach,
        FaceAndLookAtAction,
        DetectAction,
        TalkAction,
    ]
    assert actions[-1].sentence == "I found the apple in the refrigerator."


def test_closed_furniture_is_opened_to_pick_something_up(mapper: StepMapper) -> None:
    """
    The plan does not have to look for the apple first.
    """
    actions = map_call(mapper, 'pick_up(object="apple")', location="kitchen_1")

    assert describe_actions(actions) == [
        MoveAndOpenAction,
        ParkArmsAction,
        MoveAndPickUpAction,
        ParkArmsAction,
    ]


def test_robot_picks_up_the_object_it_found(mapper: StepMapper) -> None:
    """
    Both boxes of cereal are on the desk, and the smaller one comes first in the world.
    """
    cereal = mapper.context.world.get_semantic_annotation_by_name(name="big_cereal")

    map_call(mapper, 'find(object="cereal", superlative="biggest")', location="desk_1")
    pick_up, park = map_call(mapper, 'pick_up(object="cereal")')

    grounded = next(
        iter(EntityQueryLanguageGenerativeBackend().evaluate(expression=pick_up))
    )
    assert grounded.pick_up.grasp_candidate.graspable is cereal
    assert isinstance(park, ParkArmsAction)
    assert mapper.last_answer == "cereal"


@pytest.mark.parametrize(
    ("location", "words", "expected_count", "expected_action"),
    [
        ("living_room_1", "objects", "3", SearchRoomAction),
        ("desk_1", "cereals", "2", SearchSurfaceAction),
        ("refrigerator_1", "apples", "1", ParkArmsAction),
        ("bedroom_1", "cereals", "0", ParkArmsAction),
    ],
)
def test_robot_searches_for_what_it_counts(
    mapper: StepMapper,
    location: str,
    words: str,
    expected_count: str,
    expected_action: type[StatechartNode],
) -> None:
    """
    The count is what the world knows, so objects out of sight need no search.
    """
    actions = map_call(mapper, f'count(object="{words}")', location=location)

    assert mapper.last_answer == expected_count
    assert isinstance(actions[-1], expected_action)


# %% the hand
@pytest.mark.parametrize("call", ['find(object="milk")', 'pick_up(object="milk")'])
def test_object_in_the_hand_is_found_and_picked_up_already(
    holding_mapper: StepMapper, call: str
) -> None:
    """
    There is nothing left to do but to keep it close.
    """
    [action] = map_call(holding_mapper, call)

    assert isinstance(action, ParkArmsAction)


def test_object_in_the_hand_is_not_the_biggest_one_elsewhere(
    holding_mapper: StepMapper,
) -> None:
    """
    The milk is food, too, but the operator asks about the food on the desk.
    """
    world = holding_mapper.context.world
    cereal = world.get_semantic_annotation_by_name(name="big_cereal")

    *_, search, _ = map_call(
        holding_mapper,
        'find(object="food", superlative="biggest")',
        location="desk_1",
    )

    assert isinstance(search, SearchSurfaceAction)
    assert holding_mapper.found_object is cereal


def test_full_hand_picks_up_nothing_else(holding_mapper: StepMapper) -> None:
    """
    The plan has to put the milk down first.
    """
    outcome = map_call(holding_mapper, 'pick_up(object="cereal")', location="desk_1")

    assert outcome is SayToken.CANNOT_DO


@pytest.mark.parametrize(
    "call",
    [
        'give(object="milk", person="operator")',
        'place(object="milk", location="desk_1")',
    ],
)
def test_empty_hand_gives_and_places_nothing(mapper: StepMapper, call: str) -> None:
    """
    The robot does not even drive there.
    """
    assert map_call(mapper, call) is SayToken.CANNOT_DO


def test_robot_offers_the_object_within_reach_of_the_person(
    holding_mapper: StepMapper,
) -> None:
    """
    Farther away, the person could not take it.
    """
    *_, drive, _, talk = map_call(
        holding_mapper, 'give(object="milk", person="operator")'
    )

    assert locate_from(
        holding_mapper.operator, pose=drive.planar_goal_pose
    ) == pytest.approx([holding_mapper.hand_over_distance, 0, -1])
    assert talk.sentence == "Here is the milk."


# %% placing and doors
@pytest.mark.parametrize(
    "location", ["coffee_table_1", "trash_can_1", "kitchen_island_1"]
)
def test_nothing_is_opened_before_something_goes_on_top(
    holding_mapper: StepMapper, location: str
) -> None:
    """
    The top of the kitchen island is free although its drawers are closed.
    """
    actions = map_call(holding_mapper, f'place(object="milk", location="{location}")')

    assert describe_actions(actions) == [MoveAndPlaceAction, ParkArmsAction]
    assert holding_mapper.location_identifier == location


@pytest.mark.parametrize(
    "location", ["refrigerator_1", "oven_tower_1", "washing_machine_1"]
)
def test_nothing_is_dropped_into_furniture_without_boards(
    holding_mapper: StepMapper, location: str
) -> None:
    """
    The milk would fall onto the bottom of the furniture.
    """
    outcome = map_call(holding_mapper, f'place(object="milk", location="{location}")')

    assert outcome is SayToken.CANNOT_DO


def test_closed_refrigerator_with_a_board_is_opened_before_placing(
    holding_mapper: StepMapper,
) -> None:
    """
    The hand that opens is the one that holds the milk, so it puts the milk aside.
    """
    world = holding_mapper.context.world
    [refrigerator] = world.get_semantic_annotations_by_type(
        semantic_annotation_type=Fridge
    )
    with world.modify_world():
        board = ShelfLayer.create_with_new_body_in_world(
            name="refrigerator_board",
            world=world,
            world_root_T_self=refrigerator.root.global_transform,
            scale=Scale(x=0.5, y=0.55, z=0.02),
        )
        refrigerator.add_object(stored_object=board)

    mapper = create_mapper(world=world)
    actions = map_call(mapper, 'place(object="milk", location="refrigerator_1")')

    types = describe_actions(actions)
    assert types[::2] == [
        MoveAndPlaceAction,
        MoveAndOpenAction,
        MoveAndPickUpAction,
        MoveAndPlaceAction,
    ]
    assert types[1::2] == [ParkArmsAction] * 4
    inside = refrigerator.bounding_box_collection_in_frame(
        reference_frame=world.root
    ).bounding_box()
    placements = EntityQueryLanguageGenerativeBackend().evaluate(expression=actions[-2])
    for placement in itertools.islice(placements, 10):
        assert inside.contains(point=placement.place.goal_pose.position)
    assert mapper.location_identifier == "refrigerator_1"


def test_object_is_placed_with_the_hand_pointing_ahead(
    holding_mapper: StepMapper,
) -> None:
    """
    The robot cannot reach around furniture to place something from another side.
    """
    placing, _ = map_call(
        holding_mapper, 'place(object="milk", location="coffee_table_1")'
    )

    assert placing._kwargs_["place"]._type_ is ForwardReachingPlaceAction


@pytest.mark.parametrize(
    "location", ["coffee_table_1", "trash_can_1", "kitchen_island_1", "desk_1"]
)
def test_robot_puts_something_down_from_where_it_drove_to(
    mapper: StepMapper, location: str
) -> None:
    """
    It does not drive a second time if the arm reaches the free spot already.
    """
    robot = mapper.robot
    pick_up = map_call(mapper, 'pick_up(object="milk")', location="counter_top_1")
    run_plan(Sequence(nodes=pick_up), robot_extensions(robot))
    drive = map_call(mapper, f'navigate(location="{location}")')
    milk = mapper.held_object
    run_plan(Sequence(nodes=drive), robot_extensions(robot))
    stands_at = Pose2Dimensional.from_pose(pose=robot.root.global_pose)
    place = map_call(mapper, f'place(object="milk", location="{location}")')

    placing = run_plan(Sequence(nodes=place), robot_extensions(robot))

    [second_drive] = placing.statechart.get_nodes_by_type(node_type=NavigateAction)
    assert second_drive.planar_goal_pose.to_np() == pytest.approx(stands_at.to_np())
    named_world = NamedWorld(world=mapper.context.world)
    assert named_world.held_bodies.isdisjoint(milk.bodies)
    assert named_world.item_nodes[milk].place_identifier == location


def find_standing_poses(mapper: StepMapper, *, call: str) -> list[Pose2Dimensional]:
    """
    :param mapper: The mapper of the command.
    :param call: The call that puts the held object down.
    :return: The first two poses from which the robot tries it.
    """
    placing, _ = map_call(mapper, call)
    candidates = EntityQueryLanguageGenerativeBackend().evaluate(expression=placing)
    return [
        candidate.carry.navigate.planar_goal_pose
        for candidate in itertools.islice(candidates, 2)
    ]


def test_robot_tries_other_places_after_the_one_it_stands_at(
    holding_mapper: StepMapper,
) -> None:
    """
    Something may be in the way of the arm there.
    """
    drive = map_call(holding_mapper, 'navigate(location="coffee_table_1")')
    robot = holding_mapper.robot
    run_plan(Sequence(nodes=drive), robot_extensions(robot))

    here, elsewhere = find_standing_poses(
        holding_mapper, call='place(object="milk", location="coffee_table_1")'
    )

    stands_at = Pose2Dimensional.from_pose(pose=robot.root.global_pose)
    assert here.to_np() == pytest.approx(stands_at.to_np())
    assert elsewhere.to_np() != pytest.approx(stands_at.to_np())


def test_robot_tries_another_free_spot_if_the_closest_one_does_not_work(
    holding_mapper: StepMapper,
) -> None:
    """
    The arm may not get to the closest free spot from anywhere, so the robot does not
    spend all its tries on it.
    """
    placing, _ = map_call(
        holding_mapper, 'place(object="milk", location="kitchen_island_1")'
    )
    candidates = EntityQueryLanguageGenerativeBackend().evaluate(expression=placing)
    tries = PlacementsInTurn(spots=[]).tries_per_turn

    spots = []
    for candidate in itertools.islice(candidates, 2 * tries):
        spots.append(candidate.place.goal_pose)
        assert candidate.face_and_look_at.face_at.look_target is spots[-1]
        assert candidate.face_and_look_at.look_at.look_target is spots[-1]

    closest, *_ = holding_mapper.find_placing_poses(identifier="kitchen_island_1")
    assert spots[0].to_np() == pytest.approx(closest.to_np())
    assert all(spot is spots[0] for spot in spots[:tries])
    assert all(spot is spots[tries] for spot in spots[tries:])
    assert spots[tries] is not spots[0]


@dataclass(kw_only=True)
class FixedLocation(Location):
    """
    Poses in a row.
    """

    number_of_poses: int
    """
    How many poses there are.
    """

    def candidates(self) -> Iterator[Pose2Dimensional]:
        for index in range(self.number_of_poses):
            yield Pose2Dimensional(position=Point2Dimensional(x=index))


def test_every_way_to_put_something_down_is_tried_in_turn() -> None:
    """
    A spot that runs out of standing poses leaves its tries to the others.
    """
    first, second, third = (
        PlacingSpot(
            goal_pose=Pose3Dimensional(),
            standing_positions=FixedLocation(number_of_poses=number_of_poses),
        )
        for number_of_poses in (5, 1, 2)
    )

    placements = list(PlacementsInTurn(spots=[first, second, third], tries_per_turn=2))

    assert [
        (
            placement.goal_pose is spot.goal_pose,
            float(placement.standing_position.x),
        )
        for placement, spot in zip(
            placements, [first, first, second, third, third, first, first, first]
        )
    ] == [(True, x) for x in (0, 1, 0, 0, 1, 2, 3, 4)]
    assert len(placements) == 8


def test_robot_does_not_try_to_place_from_out_of_reach(
    holding_mapper: StepMapper,
) -> None:
    """
    The coffee table is in the other room.
    """
    stands_at = Pose2Dimensional.from_pose(pose=holding_mapper.robot.root.global_pose)

    poses = find_standing_poses(
        holding_mapper, call='place(object="milk", location="coffee_table_1")'
    )

    for pose in poses:
        assert pose.to_np() != pytest.approx(stands_at.to_np())


def test_only_what_stands_open_is_closed(mapper: StepMapper) -> None:
    """
    The door of the refrigerator stands open, and its drawer does not.
    """
    open_refrigerator(mapper.context.world)

    opening = map_call(mapper, 'open(location="refrigerator_1")')
    closing = map_call(mapper, 'close(location="refrigerator_1")')

    assert describe_actions(opening) == [ParkArmsAction]
    assert describe_actions(closing)[-3:] == [
        PathPlanningNavigateAction,
        CloseAction,
        ParkArmsAction,
    ]


def test_robot_drives_straight_to_the_door_after_putting_something_down(
    holding_mapper: StepMapper,
) -> None:
    """
    A way around obstacles would begin where the robot stood before.
    """
    open_refrigerator(holding_mapper.context.world)

    actions = map_call(holding_mapper, 'close(location="refrigerator_1")')

    assert describe_actions(actions) == [
        MoveAndPlaceAction,
        ParkArmsAction,
        NavigateAction,
        CloseAction,
        ParkArmsAction,
        MoveAndPickUpAction,
        ParkArmsAction,
    ]


@pytest.mark.parametrize(
    ("call", "expected_outcome"),
    [
        ('close(location="refrigerator_1")', [ParkArmsAction]),
        ('open(location="refrigerator_1")', [MoveAndOpenAction, ParkArmsAction]),
    ],
)
def test_closed_furniture_is_only_opened(
    mapper: StepMapper, call: str, expected_outcome: list[type[StatechartNode]]
) -> None:
    """
    Nothing of it stands open that could be closed.
    """
    assert describe_actions(map_call(mapper, call)) == expected_outcome


@pytest.mark.parametrize(
    "call",
    [
        'open(location="desk_1")',
        'close(location="desk_1")',
        'follow(person="operator")',
    ],
)
def test_robot_says_that_it_cannot_do_a_step(mapper: StepMapper, call: str) -> None:
    """
    The desk has no door, and the robot follows nobody.
    """
    assert map_call(mapper, call) is SayToken.CANNOT_DO


@pytest.mark.parametrize(
    "call",
    [
        'navigate(location="garage_1")',
        'place(object="milk", location="garage_1")',
        'open(location="garage_1")',
        'close(location="garage_1")',
    ],
)
def test_place_the_world_does_not_have_is_not_found(
    holding_mapper: StepMapper, call: str
) -> None:
    """
    The plan may have been written for another world.
    """
    assert map_call(holding_mapper, call) is SayToken.NOT_FOUND


# %% speaking
def test_robot_says_what_it_counted(mapper: StepMapper) -> None:
    """
    The placeholder in the plan stands for the last count.
    """
    map_call(mapper, 'count(object="cereal")', location="desk_1")
    [talk] = map_call(mapper, 'say(text="<result>")')

    assert isinstance(talk, TalkAction)
    assert talk.sentence == mapper.introduction.create_sentence(
        text=SayToken.RESULT, last_answer=mapper.last_answer, now=datetime.now()
    )


# %% carrying out steps
@pytest.mark.parametrize(
    "call",
    [
        'place(object="milk", location="coffee_table_1")',
        'place(object="milk", location="trash_can_1")',
        'place(object="milk", location="kitchen_1")',
        'open(location="refrigerator_1")',
    ],
)
def test_robot_can_stand_where_it_places_and_opens(
    holding_mapper: StepMapper, call: str
) -> None:
    """
    Every action that is left open has a way to be carried out in the home.
    """
    open_actions = [
        action for action in map_call(holding_mapper, call) if isinstance(action, Match)
    ]

    grounded = [
        next(
            iter(EntityQueryLanguageGenerativeBackend().evaluate(expression=action)),
            None,
        )
        for action in open_actions[:2]
    ]

    assert [type(action) for action in grounded] == describe_actions(open_actions[:2])


def test_robot_brings_an_object_to_another_table(home_copy: World) -> None:
    """
    Each step is mapped after the robot carried out the one before it.
    """
    mapper = create_mapper(world=home_copy)
    mapper.location_identifier = "counter_top_1"
    [milk] = home_copy.get_semantic_annotations_by_type(semantic_annotation_type=Milk)

    for call in (
        'find(object="milk")',
        'pick_up(object="milk")',
        'place(object="milk", location="kitchen_island_1")',
    ):
        run_plan(Sequence(nodes=map_call(mapper, call)), robot_extensions(mapper.robot))

    place_identifier = NamedWorld(world=home_copy).item_nodes[milk].place_identifier
    assert place_identifier == "kitchen_island_1"
