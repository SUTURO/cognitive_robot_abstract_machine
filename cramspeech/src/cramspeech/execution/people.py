"""
Turning what a plan says about people into actions of a robot.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from enum import StrEnum

from coraplex.locations.locations import FrontLocation
from coraplex.perception import (
    RoboKudoQuery,
    RoboKudoQuerying,
    RoboKudoQueryTask,
)
from coraplex.robot_plans.actions.core.navigation import (
    FaceAtAction,
    LookAtAction,
)
from coraplex.robot_plans.actions.core.speech import TalkAction
from krrood.entity_query_language.verbalization.morphology import singular
from krrood.patterns.float_enumeration import FloatEnum
from krrood_spatial_math.spatial_types import Pose3Dimensional
from semantic_digital_twin.reasoning.queries import (
    closest_object_in_a_room,
    find_the_room_of_an_object,
)
from semantic_digital_twin.robots.robot_parts import EndEffector
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import Human
from typing_extensions import TYPE_CHECKING, Self

from cramspeech.execution.driving import DriveMapper
from cramspeech.planning_core.plan_language import (
    CountPeopleStep,
    FindOutStep,
    FindPersonStep,
    PersonFeature,
    PersonReference,
    PlanStep,
    SayToken,
)

if TYPE_CHECKING:
    from cramph.node import StatechartNode
    from krrood.entity_query_language.query.match import Match
    from robokudo_msgs.msg import ObjectDesignator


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


# %% going to people and looking at them
@dataclass(kw_only=True)
class PeopleMapper(DriveMapper):
    """
    Turns what a plan says about people into drives to them, looks at them and questions
    for RoboKudo.
    """

    operator: Human
    """
    The person who gives the instructions.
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

    @property
    def held_object(self) -> IsGraspable | None:
        """
        The object in the hand of the robot, without what rests on it.
        """
        held_bodies = {
            body
            for end_effector in self.context.world.get_semantic_annotations_by_type(
                semantic_annotation_type=EndEffector
            )
            for body in end_effector.held_bodies
        }
        return next(
            (
                item
                for item in self.named_world.objects
                if not held_bodies.isdisjoint(item.bodies)
            ),
            None,
        )

    def enter_location(self, *, identifier: str) -> None:
        """
        Take a room or a place as the current location, and forget whom the robot saw at
        the last one.

        :param identifier: The identifier of the room or the place.
        """
        self.location_identifier = identifier
        self.seen_people.clear()
        self.seen_features.clear()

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
                and find_the_room_of_an_object(person) is room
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
        label = self.named_world.get_label(entity=self.held_object)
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
