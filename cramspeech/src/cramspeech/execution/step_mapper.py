"""
Turning the steps of a plan into actions of a robot.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from datetime import datetime

from coraplex.datastructures.enums import DetectionTechnique
from coraplex.locations.base import Location
from coraplex.locations.locations import (
    FrontLocation,
    NavigableLocation,
    ReachabilityLocation,
)
from coraplex.perception import RoboKudoQuery, RoboKudoQueryTask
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
from krrood_spatial_math.spatial_types import Pose3Dimensional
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
from typing_extensions import TYPE_CHECKING, Iterator

from cramspeech.execution.named_world import NamedWorld
from cramspeech.planning_core.plan_language import (
    CloseStep,
    CountObjectsStep,
    FindObjectStep,
    FindPersonStep,
    GiveStep,
    NavigateToLocationStep,
    NavigateToPersonStep,
    OpenStep,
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
    from semantic_digital_twin.robots.robot_parts import AbstractRobot, Arm, RobotCamera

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
    Whether RoboKudo is asked if it sees the person the robot drove up to.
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
    What the last comparing search or count found out.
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
                self.location_identifier = step.location
                return self.create_drive_to_location(identifier=step.location)
            case NavigateToPersonStep() | FindPersonStep():
                return self.create_visit(words=step.person)
            case FindObjectStep():
                return self.create_search(step=step)
            case CountObjectsStep():
                return self.create_count(step=step)
            case PickUpStep():
                return self.create_pick_up(step=step)
            case PlaceStep():
                self.location_identifier = step.location
                return self.create_placing(identifier=step.location)
            case OpenStep():
                self.location_identifier = step.location
                return self.create_opening(identifier=step.location)
            case CloseStep():
                self.location_identifier = step.location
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
    def create_drive_to_location(
        self, *, identifier: str
    ) -> list[StatechartNode | Match]:
        """
        :param identifier: The identifier of a room or a place.
        :return: The drive to a free spot near its middle, facing it.
        """
        root = self.context.world.root
        location = self.named_world.locations[identifier]
        floor = self.named_world.get_room(identifier=identifier).floor
        free_space = floor.navigable_space(
            robot=self.robot, margin=self.standing_clearance
        )
        middle = Point2Dimensional.from_point_3_dimensional(
            point=location.bounding_box_collection_in_frame(reference_frame=root)
            .bounding_box()
            .center,
            plane_frame=free_space.search_space.reference_frame,
        )
        spot = free_space.nearest_free_point(point=middle)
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
        self.location_identifier = self.find_room_identifier(item=person)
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

    # %% looking for objects
    def create_search(
        self, *, step: FindObjectStep
    ) -> list[StatechartNode | Match] | SayToken:
        """
        :param step: The step naming the object.
        :return: The search of the current room or place, which ends with the robot
            telling where the object is. Only parking if the object is in the hand.
        """
        if self.holds(words=step.object_name):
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
        self.location_identifier = node.place_identifier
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
        goal_pose = self.find_placing_pose(identifier=identifier)
        if goal_pose is None:
            return SayToken.CANNOT_DO
        placing = self.create_putting_down(goal_pose=goal_pose)
        if not self.is_behind_closure(goal_pose=goal_pose, identifier=identifier):
            return placing
        opening = self.create_opening(identifier=identifier)
        return opening if isinstance(opening, SayToken) else [*opening, *placing]

    def find_placing_pose(self, *, identifier: str) -> Pose3Dimensional | None:
        """
        :param identifier: The identifier of a room or a place.
        :return: The free pose there closest to the robot, or nothing if the hand is
            empty or the held object does not fit.
        """
        if self.held_object is None:
            return None
        location = self.named_world.locations[identifier]
        if isinstance(location, TrashCan):
            return self.placing_pose_finder.find_pose_above_trash_can(
                item=self.held_object, trash_can=location
            )
        return self.placing_pose_finder.find_pose_on_surfaces(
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
        self, *, goal_pose: Pose3Dimensional
    ) -> list[StatechartNode | Match]:
        """
        :param goal_pose: Where the held object goes.
        :return: The placing from wherever the pose can be reached, first from where the
            robot stands now.
        """
        standing_position = variable(
            Pose2Dimensional,
            domain=self.create_navigable_location(
                location=CurrentPoseFirstLocation(
                    location=ReachabilityLocation(
                        target_pose=goal_pose, arm=self.arm, context=self.context
                    )
                ),
                clearance=self.clearance,
            ),
        )
        return [
            a(MoveAndPlaceAction)(
                carry=a(CarryAction)(
                    navigate=a(NavigateAction)(planar_goal_pose=standing_position),
                    holding_arms=[self.arm],
                ),
                face_and_look_at=a(FaceAndLookAtAction)(
                    face_at=a(FaceAtAction)(look_target=goal_pose),
                    look_at=a(LookAtAction)(look_target=goal_pose),
                ),
                place=a(ForwardReachingPlaceAction)(
                    arm=self.arm, graspable=self.held_object, goal_pose=goal_pose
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
        goal_pose = self.find_placing_pose(
            identifier=self.named_world.places[identifier].room_identifier
        )
        if goal_pose is None:
            return SayToken.CANNOT_DO
        return [
            *self.create_putting_down(goal_pose=goal_pose),
            *actions,
            *self.create_taking(item=held_object),
        ]
