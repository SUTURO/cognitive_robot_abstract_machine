"""
Turning the steps of a plan into actions of a robot.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field, replace
from datetime import datetime
from enum import StrEnum

import numpy as np
from coraplex.datastructures.enums import DetectionTechnique
from coraplex.locations.base import Location
from coraplex.locations.locations import (
    FrontLocation,
    NavigableLocation,
    ReachabilityLocation,
)
from coraplex.perception import (
    RoboKudoQuery,
    RoboKudoQuerying,
    RoboKudoQueryTask,
)
from coraplex.plans.context_extensions import RobotAccess
from coraplex.robot_plans.actions.composite.carrying import CarryAction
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
from krrood.entity_query_language.factories import a, variable
from krrood.entity_query_language.verbalization.morphology import singular
from krrood.patterns.float_enumeration import FloatEnum
from krrood_spatial_math.spatial_types import Point3Dimensional, Pose3Dimensional
from krrood_spatial_math.spatial_types_2_dimensional import (
    Point2Dimensional,
    Pose2Dimensional,
)
from semantic_digital_twin.reasoning.placing_poses import PlacingPoseFinder
from semantic_digital_twin.reasoning.queries import closest_object_in_a_room
from semantic_digital_twin.semantic_annotations.mixins import (
    HasCaseAsRootBody,
    IsGraspable,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Floor,
    Human,
    TrashCan,
)
from typing_extensions import TYPE_CHECKING, Iterable, Iterator, Self

from cramspeech.execution.named_world import NamedWorld
from cramspeech.planning_core.plan_language import (
    CloseStep,
    CountObjectsStep,
    CountPeopleStep,
    FindObjectStep,
    FindOutStep,
    FindPersonStep,
    GiveStep,
    NavigateToLocationStep,
    NavigateToPersonStep,
    OpenStep,
    PersonFeature,
    PersonReference,
    PickUpStep,
    PlaceStep,
    PlanStep,
    SayStep,
    SayToken,
)

if TYPE_CHECKING:
    from cramph.context import StatechartContext
    from cramph.node import StatechartNode
    from krrood.entity_query_language.query.match import Match
    from robokudo_msgs.msg import ObjectDesignator
    from semantic_digital_twin.robots.robot_parts import AbstractRobot, Arm, RobotCamera

    from cramspeech.execution.introduction import RobotIntroduction


# %% what people do
class LookingHeight(FloatEnum):
    """
    How high above the floor the robot looks at people two to three meters away, in
    meters, so that the picture shows what RoboKudo needs to recognize what they do.
    """

    HANDS = 1.6
    """
    From a hand above the head down to the hips, for gestures.
    """

    BODY = 1.0
    """
    From the head to the knees of somebody who stands.
    """

    LEGS = 0.6
    """
    From the shoulders to the feet of somebody who sits.
    """


class PersonActivity(StrEnum):
    """
    What people do, in the words of the GPSR pipeline of RoboKudo.
    """

    ANY = ""
    """
    Whatever the person does.
    """

    WAVING = "waving"
    """
    A hand waves.
    """

    RAISING_LEFT_ARM = "raising left arm"
    """
    The left arm is up.
    """

    RAISING_RIGHT_ARM = "raising right arm"
    """
    The right arm is up.
    """

    POINTING_LEFT = "pointing left"
    """
    An arm points to the left.
    """

    POINTING_RIGHT = "pointing right"
    """
    An arm points to the right.
    """

    SITTING = "sitting"
    """
    The person sits.
    """

    STANDING = "standing"
    """
    The person stands.
    """

    LYING = "lying"
    """
    The person lies.
    """

    @classmethod
    def from_words(cls, *, words: str) -> Self | None:
        """
        :param words: What a plan calls people, such as ``persons raising their left
            arm``.
        :return: What they do, or nothing if RoboKudo does not recognize it.
        """
        spoken_words = {singular(word) for word in words.casefold().split()}
        if spoken_words == {PersonReference.ANYBODY}:
            return cls.ANY
        return next(
            (
                activity
                for activity in cls
                if activity is not cls.ANY and set(activity.split()) <= spoken_words
            ),
            None,
        )

    @property
    def looking_height(self) -> LookingHeight:
        """
        Where to look for people who do this.
        """
        match self:
            case PersonActivity.STANDING:
                return LookingHeight.BODY
            case PersonActivity.SITTING | PersonActivity.LYING:
                return LookingHeight.LEGS
            case _:
                return LookingHeight.HANDS

    def to_query(self) -> RoboKudoQuery:
        """
        :return: The question for everybody in the picture who does this, or for
            everybody if :meth:`is_done_by` has to tell them apart.
        """
        asks_for_everybody = self in (PersonActivity.ANY, PersonActivity.LYING)
        return replace(
            RoboKudoQuery.from_semantic_annotation(semantic_annotation=Human),
            attributes=[] if asks_for_everybody else [self],
        )

    def is_done_by(self, *, designator: ObjectDesignator) -> bool:
        """
        :param designator: One person of the answer to :meth:`to_query`.
        :return: Whether they do this, read from their posture for :attr:`LYING`.
        """
        return self is not PersonActivity.LYING or self in (
            posture.casefold() for posture in designator.attribute
        )


# %% where to stand
@dataclass(kw_only=True)
class CurrentPoseFirstLocation(Location):
    """
    Where the robot stands now if its arm is long enough to reach the target from there,
    then the poses of another location.
    """

    location: ReachabilityLocation
    """
    The other poses from which the arm reaches its target.
    """

    def candidates(self) -> Iterator[Pose2Dimensional]:
        world = self.location.context.world
        current_pose = Pose2Dimensional.from_pose(
            pose=self.location.robot.root.global_pose, plane_frame=world.root
        )
        target = Point2Dimensional.from_pose(
            pose=self.location.target_pose, plane_frame=world.root
        )
        distance = current_pose.position.euclidean_distance(other=target)
        if float(distance) <= float(self.location.arm.approximate_length()):
            yield current_pose
        yield from self.location


@dataclass(frozen=True, kw_only=True)
class Placement:
    """
    A way to put an object down.
    """

    goal_pose: Pose3Dimensional
    """
    Where the object goes.
    """

    standing_position: Pose2Dimensional
    """
    Where the robot stands meanwhile.
    """


@dataclass(kw_only=True)
class PlacingSpot:
    """
    A free place for an object.
    """

    goal_pose: Pose3Dimensional
    """
    Where the object goes.
    """

    standing_positions: Location
    """
    From where the robot reaches it, the best pose first.
    """

    def iterate_placements(self) -> Iterator[Placement]:
        """
        :return: The ways to put the object down here.
        """
        for standing_position in self.standing_positions:
            yield Placement(
                goal_pose=self.goal_pose, standing_position=standing_position
            )


@dataclass(kw_only=True)
class PlacementsInTurn(Iterable[Placement]):
    """
    The ways to put an object down at several spots, a few for each spot in turn, so
    that a spot the arm never gets to does not use up all the tries.
    """

    spots: list[PlacingSpot]
    """
    The spots, the best one first.
    """

    tries_per_turn: int = 5
    """
    How many ways of one spot come before those of the next.
    """

    def __iter__(self) -> Iterator[Placement]:
        """
        :return: The ways to put the object down, sampled only when they are asked for.
        """
        waiting = deque(spot.iterate_placements() for spot in self.spots)
        while waiting:
            placements = waiting.popleft()
            for _ in range(self.tries_per_turn):
                placement = next(placements, None)
                if placement is None:
                    break
                yield placement
            else:
                waiting.append(placements)


# %% turning plan steps into actions
@dataclass(kw_only=True)
class StepMapper:
    """
    Turns the steps of one command, one after the other, into actions of a robot.

    .. warning:: Map a step only after the one before it was carried out, since the
        actions depend on what the world looks like then.
    """

    context: StatechartContext
    """
    The world and the robot that carries out the plan.

    The world has rooms with floors.
    """

    operator: Human
    """
    The person who gives the instructions.
    """

    introduction: RobotIntroduction
    """
    What the robot says about itself and its team.
    """

    camera: RobotCamera | None = None
    """
    The camera the robot looks with, None for its default camera.
    """

    asks_robokudo_for_people: bool = False
    """
    Whether RoboKudo is asked if it sees the person the robot drove up to, and for the
    people a plan describes.
    """

    looking_distance: float = 3.0
    """
    How far from the middle of a room or a place the robot looks for people there, in
    meters, as far as the room allows.

    RoboKudo measures up to 3.5 meters.
    """

    person_tolerance: float = 1.0
    """
    How far from where a person is known to be RoboKudo may see them, in meters along
    the floor.
    """

    viewing_distances: tuple[float, ...] = (1.5, 1.6, 1.7, 1.8, 1.9, 2.0)
    """
    How far in front of a person the robot may stand to look at them, in meters, the
    best distance first.
    """

    hand_over_distance: float = 1.1
    """
    How far in front of a person the robot stands to hand something over, in meters.
    """

    eye_height: float = 1.5
    """
    How high above the floor the robot looks at a person, in meters.
    """

    clearance: float = 0.1
    """
    How far the base keeps from obstacles beyond its radius while it drives and where it
    reaches for something, in meters.
    """

    standing_clearance: float = 0.15
    """
    How far the base keeps from obstacles where a drive around them ends, in meters,
    which is more than :attr:`clearance` so that a way leads there.
    """

    placing_pose_finder: PlacingPoseFinder = field(default_factory=PlacingPoseFinder)
    """
    Finds where to put things down.
    """

    named_world: NamedWorld = field(init=False)
    """
    What the names in the plan stand for before the current step.
    """

    location_identifier: str = field(init=False)
    """
    The room or place the last step was about, at first the room of the robot.
    """

    found_object: IsGraspable | None = field(init=False, default=None)
    """
    The object the last search was for.
    """

    last_answer: str | None = field(init=False, default=None)
    """
    What the last comparing search, count or look at a person found out.
    """

    seen_people: dict[str, dict[str, Pose3Dimensional]] = field(
        init=False, default_factory=dict
    )
    """
    Where the last look for some people at the current location showed whom, by what the
    plan calls them and by the number the belief state of RoboKudo gives each of them.
    """

    seen_features: dict[str, dict[PersonFeature, str]] = field(
        init=False, default_factory=dict
    )
    """
    What RoboKudo recognized about the people of each :class:`FindOutStep` at the
    current location, by what the plan calls them.
    """

    def __post_init__(self) -> None:
        """
        Start in the room of the robot.
        """
        self.named_world = NamedWorld(world=self.context.world)
        self.location_identifier = self.find_room_identifier(item=self.robot)

    def create_actions(
        self, *, step: PlanStep
    ) -> list[StatechartNode | Match] | SayToken:
        """
        :param step: The next step of the command. Placing and giving are about the
            object in the hand, whatever the step calls it.
        :return: The actions that carry out the step, in order, or what the robot has to
            say instead because it cannot carry it out in the current world.
        """
        self.named_world = NamedWorld(world=self.context.world)
        match step:
            case NavigateToLocationStep() | PlaceStep() | OpenStep() | CloseStep() if (
                step.location not in self.named_world.locations
            ):
                return SayToken.NOT_FOUND
            case NavigateToLocationStep():
                self.enter_location(identifier=step.location)
                return self.create_drive_to_location(identifier=step.location)
            case FindPersonStep() if self.seen_people.get(step.person):
                seen_at = self.locate_known_person(words=step.person)
                return [FaceAtAction(look_target=seen_at)]
            case NavigateToPersonStep() | FindPersonStep():
                return self.create_visit(words=step.person)
            case FindObjectStep():
                return self.create_search(step=step)
            case CountObjectsStep():
                return self.create_count(step=step)
            case CountPeopleStep() if step.person in self.seen_people:
                self.last_answer = str(len(self.seen_people[step.person]))
                return [self.create_parking()]
            case FindOutStep() if step.feature in self.seen_features.get(
                step.person, {}
            ):
                self.last_answer = self.seen_features[step.person][step.feature]
                return [self.create_parking()]
            case FindOutStep(feature=PersonFeature.POSE | PersonFeature.GESTURE) if (
                self.asks_robokudo_for_people
            ):
                return SayToken.NOT_FOUND
            case PickUpStep():
                return self.create_pick_up(step=step)
            case PlaceStep():
                self.enter_location(identifier=step.location)
                return self.create_placing(identifier=step.location)
            case OpenStep():
                self.enter_location(identifier=step.location)
                return self.create_opening(identifier=step.location)
            case CloseStep():
                self.enter_location(identifier=step.location)
                return self.create_closing(identifier=step.location)
            case GiveStep():
                return self.create_hand_over(words=step.person)
            case SayStep():
                sentence = self.introduction.create_sentence(
                    text=step.text, last_answer=self.last_answer, now=datetime.now()
                )
                return [TalkAction(sentence=sentence)]
            case _:
                return SayToken.CANNOT_DO

    # %% the robot
    @property
    def robot(self) -> AbstractRobot:
        """
        The robot that carries out the plan.
        """
        return self.context.require_extension(extension_type=RobotAccess).robot

    @property
    def arm(self) -> Arm:
        """
        The arm the robot handles things with.
        """
        return self.robot.all_arms[0]

    @property
    def held_object(self) -> IsGraspable | None:
        """
        The object in the hand of the robot, without what rests on it.
        """
        return next(
            (
                item
                for item in self.named_world.objects
                if not self.named_world.held_bodies.isdisjoint(item.bodies)
            ),
            None,
        )

    def find_room_identifier(self, *, item: Human | AbstractRobot) -> str:
        """
        :param item: A person or the robot.
        :return: The identifier of the room they are in.
        """
        room = self.named_world.find_room(item=item)
        return self.named_world.named_entities.floors[room].room_identifier

    # %% driving
    def enter_location(self, *, identifier: str) -> None:
        """
        Take a room or a place as the current location, and forget whom the robot saw at
        the last one.

        :param identifier: The identifier of the room or the place.
        """
        self.location_identifier = identifier
        self.seen_people.clear()
        self.seen_features.clear()

    def find_location_middle(self, *, identifier: str) -> Point3Dimensional:
        """
        :param identifier: The identifier of a room or a place.
        :return: Its middle, relative to the root of the world.
        """
        return (
            self.named_world.locations[identifier]
            .bounding_box_collection_in_frame(reference_frame=self.context.world.root)
            .bounding_box()
            .center
        )

    def create_drive_to_location(
        self,
        *,
        identifier: str,
        distance: float = 0.0,
        number_of_directions: int = 16,
        inset: float = 0.1,
    ) -> list[StatechartNode | Match]:
        """
        :param identifier: The identifier of a room or a place.
        :param distance: How far from its middle the robot is to stand, in meters.
        :param number_of_directions: In how many directions from its middle a spot is
            looked for.
        :param inset: The share of the way back to the middle the robot keeps from the
            outermost free spot.
        :return: The drive to a free spot about that far from the middle, or as far as
            the floor allows, facing the middle.
        """
        root = self.context.world.root
        floor = self.named_world.get_room(identifier=identifier).floor
        free_space = floor.navigable_space(
            robot=self.robot, margin=self.standing_clearance
        )
        middle = Point2Dimensional.from_point_3_dimensional(
            point=self.find_location_middle(identifier=identifier),
            plane_frame=free_space.search_space.reference_frame,
        )
        free_spots = [
            free_space.nearest_free_point(
                point=Point2Dimensional(
                    x=middle.x + distance * math.cos(direction),
                    y=middle.y + distance * math.sin(direction),
                    reference_frame=middle.reference_frame,
                )
            )
            for direction in np.linspace(
                0, math.tau, number_of_directions, endpoint=False
            )
        ]
        edge = max(
            free_spots,
            key=lambda free_spot: float(free_spot.euclidean_distance(other=middle)),
        )
        spot = free_space.nearest_free_point(point=edge + (middle - edge) * inset)
        goal = Pose2Dimensional(
            spot, yaw=math.atan2(float(middle.y - spot.y), float(middle.x - spot.x))
        )
        return self.create_drive(
            goal=Pose2Dimensional.from_pose(pose=goal.pose, plane_frame=root)
        )

    def create_drive(self, *, goal: Pose2Dimensional) -> list[StatechartNode | Match]:
        """
        :param goal: Where the base drives to.
        :return: The drive around obstacles with the arm parked.
        """
        return [
            GetReadyToDriveAction(camera=self.camera),
            self.create_parking(),
            PathPlanningNavigateAction(
                planar_goal_pose=goal,
                obstacle_clearance=self.clearance,
            ),
        ]

    def create_navigable_location(
        self, *, location: Location, clearance: float
    ) -> NavigableLocation:
        """
        :param location: Poses for the base.
        :param clearance: How far the base has to keep from obstacles, in meters.
        :return: Those of the poses at which the base has that space on some floor.
        """
        return NavigableLocation(
            location=location,
            context=self.context,
            floors=self.context.world.get_semantic_annotations_by_type(
                semantic_annotation_type=Floor
            ),
            obstacle_clearance=clearance,
        )

    def create_parking(self) -> ParkArmsAction:
        """
        :return: The move of the arms close to the body.
        """
        return ParkArmsAction(arms=self.robot.all_arms)

    # %% people
    def create_visit(self, *, words: str) -> list[StatechartNode | Match] | SayToken:
        """
        :param words: What the plan calls the person.
        :return: The drive to the front of the person and, if RoboKudo is asked, the look
            at them that fails unless it sees a person.
        """
        person = self.find_person(words=words)
        if person is None:
            return SayToken.NOT_FOUND
        drive = self.create_drive_to_person(
            person=person, distances=self.viewing_distances
        )
        if isinstance(drive, SayToken) or not self.asks_robokudo_for_people:
            return drive
        eyes = Pose3Dimensional.from_xyz_rpy(
            z=self.eye_height, reference_frame=person.root
        )
        return [
            *drive,
            LookAtAction(look_target=eyes, camera=self.camera),
            RoboKudoQueryTask(
                query=RoboKudoQuery.from_semantic_annotation(semantic_annotation=Human)
            ),
        ]

    def create_drive_to_person(
        self, *, person: Human, distances: tuple[float, ...]
    ) -> list[StatechartNode | Match] | SayToken:
        """
        :param person: The person to drive to.
        :param distances: How far in front of them the robot may stand, in meters.
        :return: The drive to the front of the person and the turn towards them.
        """
        goals = self.create_navigable_location(
            location=FrontLocation(target=person.root, distances=list(distances)),
            clearance=self.standing_clearance,
        )
        goal = next(iter(goals), None)
        if goal is None:
            return SayToken.CANNOT_DO
        self.enter_location(identifier=self.find_room_identifier(item=person))
        return [
            *self.create_drive(goal=goal),
            FaceAtAction(look_target=Pose3Dimensional(reference_frame=person.root)),
        ]

    def find_person(self, *, words: str) -> Human | None:
        """
        :param words: What the plan calls the person. Clothes and gestures name nobody.
        :return: The person, which for anybody is the one closest to the robot in the
            current room who is not the operator. Nothing if there is no such person.
        """
        name = singular(words.casefold())
        if name == PersonReference.OPERATOR:
            return self.operator
        people = closest_object_in_a_room(
            main_body=self.robot.root, object_type=Human
        ).evaluate()
        if name != PersonReference.ANYBODY:
            return next(
                (
                    person
                    for person in people
                    if person.name.name.casefold() == words.casefold()
                ),
                None,
            )
        room = self.named_world.get_room(identifier=self.location_identifier)
        return next(
            (
                person
                for person in people
                if person is not self.operator
                and self.named_world.find_room(item=person) is room
            ),
            None,
        )

    def create_hand_over(
        self, *, words: str
    ) -> list[StatechartNode | Match] | SayToken:
        """
        :param words: What the plan calls the person.
        :return: The drive to within reach of the person and the offer of the held
            object, which stays in the hand.
        """
        if self.held_object is None:
            return SayToken.CANNOT_DO
        person = self.find_person(words=words)
        if person is None:
            return SayToken.NOT_FOUND
        drive = self.create_drive_to_person(
            person=person, distances=(self.hand_over_distance,)
        )
        if isinstance(drive, SayToken):
            return drive
        label = self.named_world.item_nodes[self.held_object].label
        return [*drive, TalkAction(sentence=f"Here is the {label}.")]

    # %% people the camera sees
    def create_person_query(self, *, step: PlanStep) -> RoboKudoQuery | None:
        """
        :param step: The next step of the command.
        :return: What to ask RoboKudo after :meth:`create_look_at_people`, before the
            step is turned into actions. Nothing if the step needs no answer or RoboKudo
            does not recognize whom it describes.
        """
        if not self.asks_robokudo_for_people:
            return None
        match step:
            case FindOutStep(feature=PersonFeature.POSE | PersonFeature.GESTURE):
                is_known = self.locate_known_person(words=step.person) is not None
                activity = PersonActivity.ANY if is_known else None
            case FindPersonStep() if self.find_person(words=step.person) is not None:
                return None
            case FindPersonStep() | CountPeopleStep():
                activity = PersonActivity.from_words(words=step.person)
            case _:
                return None
        return None if activity is None else activity.to_query()

    def create_look_at_people(
        self, *, step: FindPersonStep | CountPeopleStep | FindOutStep
    ) -> list[StatechartNode | Match]:
        """
        :param step: A step :meth:`create_person_query` returned a question for.
        :return: The look at the person the step finds something out about, else the
            drive to where the robot sees most of the current location and the look at
            it.
        """
        if isinstance(step, FindOutStep):
            asks_for_pose = step.feature == PersonFeature.POSE
            stands_at = self.locate_known_person(words=step.person)
            look_target = Pose3Dimensional.from_xyz_rpy(
                x=stands_at.x,
                y=stands_at.y,
                z=LookingHeight.BODY if asks_for_pose else LookingHeight.HANDS,
                reference_frame=stands_at.reference_frame,
            )
            return [
                FaceAtAction(look_target=look_target),
                LookAtAction(look_target=look_target, camera=self.camera),
            ]
        ahead = Pose3Dimensional.from_xyz_rpy(
            x=self.looking_distance,
            z=PersonActivity.from_words(words=step.person).looking_height,
            reference_frame=self.robot.root,
        )
        return [
            *self.create_drive_to_location(
                identifier=self.location_identifier, distance=self.looking_distance
            ),
            LookAtAction(look_target=ahead, camera=self.camera),
        ]

    def remember_people(
        self,
        *,
        step: FindPersonStep | CountPeopleStep | FindOutStep,
        designators: list[ObjectDesignator],
    ) -> None:
        """
        Remember what one look at people showed.

        :param step: A step :meth:`create_person_query` returned a question for.
        :param designators: What RoboKudo answered to :meth:`create_person_query`.
        """
        if not isinstance(step, FindOutStep):
            self.seen_people[step.person] = {
                designator.uid: self.locate_person(designator=designator)
                for designator in designators
                if designator.pose and self.is_meant(designator=designator, step=step)
            }
            return
        known_pose = self.locate_known_person(words=step.person)
        seen_person = min(
            (
                designator
                for designator in designators
                if designator.pose
                and self.is_seen_at(designator=designator, known_pose=known_pose)
            ),
            key=lambda designator: self.measure_offset(
                designator=designator, known_pose=known_pose
            ),
            default=None,
        )
        self.seen_features[step.person] = (
            {} if seen_person is None else self.read_features(designator=seen_person)
        )

    def locate_person(self, *, designator: ObjectDesignator) -> Pose3Dimensional:
        """
        :param designator: One person of an answer of RoboKudo.
        :return: Where it sees them, relative to the root of the world.
        """
        world = self.context.world
        return world.transform(
            spatial_object=RoboKudoQuerying.pose_in(
                world=world, pose_stamped=designator.pose[0]
            ),
            target_frame=world.root,
        )

    def is_meant(
        self, *, designator: ObjectDesignator, step: FindPersonStep | CountPeopleStep
    ) -> bool:
        """
        :param designator: One person of an answer of RoboKudo.
        :param step: The step describing people.
        :return: Whether the step describes them. The operator can be counted, but is
            not found as somebody else.
        """
        if isinstance(step, FindPersonStep) and self.is_seen_at(
            designator=designator, known_pose=self.operator.root.global_pose
        ):
            return False
        activity = PersonActivity.from_words(words=step.person)
        return activity.is_done_by(designator=designator)

    def measure_offset(
        self, *, designator: ObjectDesignator, known_pose: Pose3Dimensional
    ) -> float:
        """
        :param designator: One person of an answer of RoboKudo.
        :param known_pose: Where a person is known to be, relative to the root of the
            world.
        :return: How far from there RoboKudo sees the person, in meters along the floor.
        """
        seen_at = self.locate_person(designator=designator)
        return math.hypot(
            float(seen_at.x - known_pose.x), float(seen_at.y - known_pose.y)
        )

    def is_seen_at(
        self, *, designator: ObjectDesignator, known_pose: Pose3Dimensional
    ) -> bool:
        """
        :param designator: One person of an answer of RoboKudo.
        :param known_pose: Where a person is known to be, relative to the root of the
            world.
        :return: Whether the two can be the same person, see :attr:`person_tolerance`.
        """
        offset = self.measure_offset(designator=designator, known_pose=known_pose)
        return offset <= self.person_tolerance

    @staticmethod
    def read_features(*, designator: ObjectDesignator) -> dict[PersonFeature, str]:
        """
        :param designator: One person of an answer of RoboKudo about anybody.
        :return: The words for their posture and for their gesture, as far as there are
            any.
        """
        words = {
            PersonFeature.POSE: designator.attribute,
            PersonFeature.GESTURE: designator.description,
        }
        return {
            feature: " and ".join(names).casefold()
            for feature, names in words.items()
            if names
        }

    def locate_known_person(self, *, words: str) -> Pose3Dimensional | None:
        """
        :param words: What the plan calls the person.
        :return: Where the person stands in the world, else where the last look for them
            saw the one closest to the middle of the current location. Nothing if it saw
            nobody.
        """
        person = self.find_person(words=words)
        if person is not None:
            return person.root.global_pose
        middle = self.find_location_middle(identifier=self.location_identifier)
        return min(
            self.seen_people.get(words, {}).values(),
            key=lambda pose: float(pose.position.euclidean_distance(other=middle)),
            default=None,
        )

    # %% looking for objects
    def create_search(
        self, *, step: FindObjectStep
    ) -> list[StatechartNode | Match] | SayToken:
        """
        :param step: The step naming the object.
        :return: The search of the current room or place, which ends with the robot
            telling where the object is. Only parking if the object is in the hand and
            not to be compared with others.
        """
        if step.superlative is None and self.holds(words=step.object_name):
            self.found_object = self.held_object
            return [self.create_parking()]
        matches = self.named_world.find_objects(
            words=step.object_name,
            location_identifier=self.location_identifier,
            superlative=step.superlative,
        )
        if not matches:
            return SayToken.NOT_FOUND
        item = matches[0]
        node = self.named_world.item_nodes[item]
        search = (
            self.create_look_inside(item=item)
            if node.is_enclosed
            else self.create_open_search(item=item)
        )
        if isinstance(search, SayToken):
            return search
        self.found_object = item
        if step.superlative is not None:
            self.last_answer = node.label
        self.enter_location(identifier=node.place_identifier)
        place = self.named_world.places[node.place_identifier]
        preposition = "in" if node.is_enclosed else "on"
        sentence = f"I found the {node.label} {preposition} the {place.label}."
        return [*search, TalkAction(sentence=sentence)]

    def holds(self, *, words: str) -> bool:
        """
        :param words: What the plan calls an object.
        :return: Whether the words name the object in the hand.
        """
        return self.held_object is not None and self.named_world.is_called(
            item=self.held_object, words=words
        )

    def create_open_search(
        self, *, item: IsGraspable
    ) -> list[StatechartNode | Match] | SayToken:
        """
        :param item: An object in the current room or place that is not enclosed.
        :return: The search of the open furniture of the current room. Only of the
            surface under the object if the step before named its furniture or it is on a
            case, or that it cannot be done if the furniture has no surface.
        """
        place_identifier = self.named_world.item_nodes[item].place_identifier
        room = self.named_world.get_room(identifier=place_identifier)
        if self.named_world.locations[
            self.location_identifier
        ] is room and not isinstance(
            self.named_world.locations[place_identifier], HasCaseAsRootBody
        ):
            search: StatechartNode = SearchRoomAction(
                object_type=type(item),
                room=room,
                detects_only_in_room=True,
                camera=self.camera,
                obstacle_clearance=self.clearance,
            )
        else:
            surface = self.named_world.find_surface_under(item=item)
            if surface is None:
                return SayToken.CANNOT_DO
            search = SearchSurfaceAction(
                object_type=type(item),
                surface=surface,
                floors=[room.floor],
                detection_room=room,
                camera=self.camera,
                obstacle_clearance=self.clearance,
            )
        return [
            GetReadyToDriveAction(camera=self.camera),
            self.create_parking(),
            search,
        ]

    def create_look_inside(
        self, *, item: IsGraspable
    ) -> list[StatechartNode | Match] | SayToken:
        """
        :param item: An object inside furniture that opens.
        :return: The look inside, after the first door or drawer was opened if the
            furniture is closed, or that it cannot be done with a hand that stays full.
        """
        identifier = self.named_world.item_nodes[item].place_identifier
        item_pose = Pose3Dimensional(reference_frame=item.root)
        look: list[StatechartNode | Match] = [
            FaceAndLookAtAction(
                face_at=FaceAtAction(look_target=item_pose),
                look_at=LookAtAction(look_target=item_pose, camera=self.camera),
            ),
            DetectAction(
                technique=DetectionTechnique.TYPES,
                object_sem_annotation=type(item),
                camera=self.camera,
                accept_first_if_multiple=True,
            ),
        ]
        if not self.named_world.is_closed(identifier=identifier):
            return [*self.create_drive_to_location(identifier=identifier), *look]
        return self.create_with_empty_hand(
            actions=[*self.create_first_opening(identifier=identifier), *look],
            identifier=identifier,
        )

    def create_count(
        self, *, step: CountObjectsStep
    ) -> list[StatechartNode | Match] | SayToken:
        """
        Remember the number of matching objects the world has at the current location.

        :param step: The step naming the objects.
        :return: The search for one of them that is not enclosed, or only parking if
            there is none.
        """
        items = self.named_world.find_objects(
            words=step.object_name, location_identifier=self.location_identifier
        )
        self.last_answer = str(len(items))
        for item in items:
            if not self.named_world.item_nodes[item].is_enclosed:
                return self.create_open_search(item=item)
        return [self.create_parking()]

    # %% picking up and placing
    def create_pick_up(
        self, *, step: PickUpStep
    ) -> list[StatechartNode | Match] | SayToken:
        """
        :param step: The step naming the object.
        :return: The pick-up, after the furniture was opened if the object is behind its
            door, or only parking if the object is in the hand already.
        """
        if self.holds(words=step.object_name):
            return [self.create_parking()]
        matches = self.named_world.find_objects(
            words=step.object_name, location_identifier=self.location_identifier
        )
        if not matches:
            return SayToken.NOT_FOUND
        if self.held_object is not None:
            return SayToken.CANNOT_DO
        item = self.found_object if self.found_object in matches else matches[0]
        node = self.named_world.item_nodes[item]
        taking = self.create_taking(item=item)
        if node.is_enclosed and self.named_world.is_closed(
            identifier=node.place_identifier
        ):
            opening = self.create_first_opening(identifier=node.place_identifier)
            return [*opening, *taking]
        return taking

    def create_taking(self, *, item: IsGraspable) -> list[StatechartNode | Match]:
        """
        :param item: The object to take into the empty hand.
        :return: The pick-up from wherever the object can be reached.
        """
        return [
            MoveAndPickUpAction.from_graspable_by_closest_grasps(
                graspable=item,
                arm=self.arm,
                context=self.context,
                free_floor_clearance=self.clearance,
            ),
            self.create_parking(),
        ]

    def create_placing(
        self, *, identifier: str
    ) -> list[StatechartNode | Match] | SayToken:
        """
        :param identifier: The identifier of the room or place for the held object.
        :return: The placing, after the furniture was opened if the object goes inside.
        """
        goal_poses = self.find_placing_poses(identifier=identifier)
        if not goal_poses:
            return SayToken.CANNOT_DO
        goes_inside = self.is_behind_closure(
            goal_pose=goal_poses[0], identifier=identifier
        )
        placing = self.create_putting_down(
            goal_poses=[
                goal_pose
                for goal_pose in goal_poses
                if self.is_behind_closure(goal_pose=goal_pose, identifier=identifier)
                == goes_inside
            ]
        )
        if not goes_inside:
            return placing
        opening = self.create_opening(identifier=identifier)
        return opening if isinstance(opening, SayToken) else [*opening, *placing]

    def find_placing_poses(self, *, identifier: str) -> list[Pose3Dimensional]:
        """
        :param identifier: The identifier of a room or a place.
        :return: The free poses there, the closest to the robot first; none if the hand
            is empty or the held object does not fit.
        """
        if self.held_object is None:
            return []
        location = self.named_world.locations[identifier]
        if isinstance(location, TrashCan):
            return [
                self.placing_pose_finder.find_pose_above_trash_can(
                    item=self.held_object, trash_can=location
                )
            ]
        return self.placing_pose_finder.find_poses_on_surfaces(
            item=self.held_object,
            surfaces=self.named_world.find_surfaces(identifier=identifier),
            near=self.robot.root.global_pose,
        )

    def is_behind_closure(
        self, *, goal_pose: Pose3Dimensional, identifier: str
    ) -> bool:
        """
        :param goal_pose: A pose at the place, in the frame of the world root.
        :param identifier: The identifier of a room or a place.
        :return: Whether the place is closed and the pose is inside, not on top.
        """
        if not self.named_world.is_closed(identifier=identifier):
            return False
        furniture = self.named_world.locations[identifier]
        box = furniture.bounding_box_collection_in_frame(
            reference_frame=self.context.world.root
        ).bounding_box()
        return float(goal_pose.z) < box.max_z

    def create_putting_down(
        self, *, goal_poses: list[Pose3Dimensional], number_of_spots: int = 5
    ) -> list[StatechartNode | Match]:
        """
        :param goal_poses: Where the held object may go, the best pose first.
        :param number_of_spots: How many of the poses are tried at most.
        :return: The placing from wherever one of the poses can be reached, first at the
            best one from where the robot stands now.
        """
        placement = variable(
            Placement,
            domain=PlacementsInTurn(
                spots=[
                    PlacingSpot(
                        goal_pose=goal_pose,
                        standing_positions=self.create_navigable_location(
                            location=CurrentPoseFirstLocation(
                                location=ReachabilityLocation(
                                    target_pose=goal_pose,
                                    arm=self.arm,
                                    context=self.context,
                                )
                            ),
                            clearance=self.clearance,
                        ),
                    )
                    for goal_pose in goal_poses[:number_of_spots]
                ]
            ),
        )
        return [
            a(MoveAndPlaceAction)(
                carry=a(CarryAction)(
                    navigate=a(NavigateAction)(
                        planar_goal_pose=placement.standing_position
                    ),
                    holding_arms=[self.arm],
                ),
                face_and_look_at=a(FaceAndLookAtAction)(
                    face_at=a(FaceAtAction)(look_target=placement.goal_pose),
                    look_at=a(LookAtAction)(look_target=placement.goal_pose),
                ),
                place=a(ForwardReachingPlaceAction)(
                    arm=self.arm,
                    graspable=self.held_object,
                    goal_pose=placement.goal_pose,
                ),
            ),
            self.create_parking(),
        ]

    # %% opening and closing
    def create_opening(
        self, *, identifier: str
    ) -> list[StatechartNode | Match] | SayToken:
        """
        :param identifier: The identifier of a room or a place.
        :return: The opening of its first door, or drawer if it has no door. Only
            parking if one of them stands open.
        """
        if not self.named_world.find_closures(identifier=identifier):
            return SayToken.CANNOT_DO
        if not self.named_world.is_closed(identifier=identifier):
            return [self.create_parking()]
        return self.create_with_empty_hand(
            actions=self.create_first_opening(identifier=identifier),
            identifier=identifier,
        )

    def create_first_opening(self, *, identifier: str) -> list[StatechartNode | Match]:
        """
        :param identifier: The identifier of a closed place.
        :return: The opening of its first door, or drawer if it has no door, with the
            empty hand.
        """
        closure = self.named_world.find_closures(identifier=identifier)[0]
        return [
            MoveAndOpenAction.from_handle_by_closest_grasps(
                handle=closure.handle, arm=self.arm, context=self.context
            ),
            self.create_parking(),
        ]

    def create_closing(
        self, *, identifier: str
    ) -> list[StatechartNode | Match] | SayToken:
        """
        :param identifier: The identifier of a room or a place.
        :return: The closing of all its doors and drawers that stand open, or only
            parking if none does.
        """
        closures = self.named_world.find_closures(identifier=identifier)
        if not closures:
            return SayToken.CANNOT_DO
        if self.named_world.is_closed(identifier=identifier):
            return [self.create_parking()]
        actions = self.create_drive_to_location(identifier=identifier)
        if self.held_object is not None:
            # The way around obstacles would begin where the robot stands now.
            actions = [NavigateAction(planar_goal_pose=actions[-1].planar_goal_pose)]
        for closure in closures:
            if self.named_world.stands_open(closure=closure):
                actions += [
                    CloseAction.from_handle(handle=closure.handle, arm=self.arm),
                    self.create_parking(),
                ]
        return self.create_with_empty_hand(actions=actions, identifier=identifier)

    def create_with_empty_hand(
        self, *, actions: list[StatechartNode | Match], identifier: str
    ) -> list[StatechartNode | Match] | SayToken:
        """
        :param actions: Actions that need an empty hand.
        :param identifier: The identifier of the place they are about.
        :return: The actions, between putting the held object down on other furniture in
            the room and picking it up again if there is one.
        """
        held_object = self.held_object
        if held_object is None:
            return actions
        goal_poses = self.find_placing_poses(
            identifier=self.named_world.places[identifier].room_identifier
        )
        if not goal_poses:
            return SayToken.CANNOT_DO
        return [
            *self.create_putting_down(goal_poses=goal_poses),
            *actions,
            *self.create_taking(item=held_object),
        ]
