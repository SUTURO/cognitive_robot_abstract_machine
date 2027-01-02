"""
Turning the steps of a plan into actions of a robot.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from datetime import datetime

from coraplex.datastructures.enums import DetectionTechnique
from coraplex.locations.base import Location
from coraplex.locations.locations import ReachabilityLocation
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
)
from coraplex.robot_plans.actions.core.placing import ForwardReachingPlaceAction
from coraplex.robot_plans.actions.core.speech import TalkAction
from krrood.entity_query_language.factories import a, variable
from krrood_spatial_math.spatial_types import Pose3Dimensional
from krrood_spatial_math.spatial_types_2_dimensional import (
    Point2Dimensional,
    Pose2Dimensional,
)
from semantic_digital_twin.reasoning.placing_poses import PlacingPoseFinder
from semantic_digital_twin.reasoning.queries import is_open
from semantic_digital_twin.semantic_annotations.mixins import (
    HasCaseAsRootBody,
    IsGraspable,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import TrashCan
from typing_extensions import TYPE_CHECKING, Iterable, Iterator

from cramspeech.execution.named_world import NamedWorld
from cramspeech.execution.people import PeopleMapper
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
    PickUpStep,
    PlaceStep,
    PlanStep,
    SayStep,
    SayToken,
)

if TYPE_CHECKING:
    from cramph.node import StatechartNode
    from krrood.entity_query_language.query.match import Match
    from semantic_digital_twin.robots.robot_parts import Arm

    from cramspeech.execution.introduction import RobotIntroduction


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

    standing_positions: Iterable[Pose2Dimensional]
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
    The ways to put an object down at several spots, a few for each spot in turn.
    """

    spots: list[PlacingSpot]
    """
    The spots, the best one first.
    """

    placements_per_turn: int = 5
    """
    How many ways of one spot come before those of the next.
    """

    def __iter__(self) -> Iterator[Placement]:
        """
        :return: The ways to put the object down, those at the first spot first.
        """
        waiting = deque(spot.iterate_placements() for spot in self.spots)
        while waiting:
            placements = waiting.popleft()
            for _ in range(self.placements_per_turn):
                placement = next(placements, None)
                if placement is None:
                    break
                yield placement
            else:
                waiting.append(placements)


# %% turning plan steps into actions
@dataclass(kw_only=True)
class StepMapper(PeopleMapper):
    """
    Turns the steps of one command, one after the other, into actions of a robot.

    .. warning:: Map a step only after the one before it was carried out, since the
        actions depend on what the world looks like then.
    """

    introduction: RobotIntroduction
    """
    What the robot says about itself and its team.
    """

    placing_pose_finder: PlacingPoseFinder = field(default_factory=PlacingPoseFinder)
    """
    Finds where to put things down.
    """

    found_object: IsGraspable | None = field(init=False, default=None)
    """
    The object the last search was for.
    """

    last_answer: str | None = field(init=False, default=None)
    """
    What the last comparing search, count or look at a person found out.
    """

    @property
    def arm(self) -> Arm:
        """
        The arm the robot handles things with.
        """
        return self.robot.all_arms[0]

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
        is_enclosed = self.named_world.is_object_enclosed(item=item)
        search = (
            self.create_look_inside(item=item)
            if is_enclosed
            else self.create_open_search(item=item)
        )
        if isinstance(search, SayToken):
            return search
        self.found_object = item
        item_label = self.named_world.get_label(entity=item)
        if step.superlative is not None:
            self.last_answer = item_label
        place = self.named_world.get_place_of_object(item=item)
        place_identifier = self.named_world.get_identifier(entity=place)
        self.enter_location(identifier=place_identifier)
        place_label = self.named_world.get_label(entity=place)
        preposition = "in" if is_enclosed else "on"
        sentence = f"I found the {item_label} {preposition} the {place_label}."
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
        place_identifier = self.named_world.get_identifier(
            entity=self.named_world.get_place_of_object(item=item)
        )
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
        identifier = self.named_world.get_identifier(
            entity=self.named_world.get_place_of_object(item=item)
        )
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
            if not self.named_world.is_object_enclosed(item=item):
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
        place_identifier = self.named_world.get_identifier(
            entity=self.named_world.get_place_of_object(item=item)
        )
        taking = self.create_taking(item=item)
        if self.named_world.is_object_enclosed(
            item=item
        ) and self.named_world.is_closed(identifier=place_identifier):
            opening = self.create_first_opening(identifier=place_identifier)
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
        placing = self.create_putting_down(goal_poses=goal_poses)
        if not self.is_behind_closure(goal_pose=goal_poses[0], identifier=identifier):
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
            if is_open(annotation=closure):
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
        room_identifier = self.named_world.get_identifier(
            entity=self.named_world.get_room(identifier=identifier)
        )
        goal_poses = self.find_placing_poses(identifier=room_identifier)
        if not goal_poses:
            return SayToken.CANNOT_DO
        return [
            *self.create_putting_down(goal_poses=goal_poses),
            *actions,
            *self.create_taking(item=held_object),
        ]
