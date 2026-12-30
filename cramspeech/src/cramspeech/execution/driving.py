"""
Turning the places a plan names into drives of a robot.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from coraplex.locations.base import Location
from coraplex.locations.locations import NavigableLocation
from coraplex.plans.context_extensions import RobotAccess
from coraplex.robot_plans.actions.core.navigation import (
    GetReadyToDriveAction,
    PathPlanningNavigateAction,
)
from coraplex.robot_plans.actions.core.robot_body import ParkArmsAction
from krrood_spatial_math.spatial_types import Point3Dimensional
from krrood_spatial_math.spatial_types_2_dimensional import (
    Point2Dimensional,
    Pose2Dimensional,
)
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Floor,
    Human,
)
from typing_extensions import TYPE_CHECKING

from cramspeech.execution.named_world import NamedWorld

if TYPE_CHECKING:
    from cramph.context import StatechartContext
    from cramph.node import StatechartNode
    from krrood.entity_query_language.query.match import Match
    from semantic_digital_twin.robots.robot_parts import AbstractRobot, Arm, RobotCamera


# %% driving to places
@dataclass(kw_only=True)
class DriveMapper:
    """
    Turns the places a plan names into drives of the robot to them.
    """

    context: StatechartContext
    """
    The world and the robot that carries out the plan.

    The world has rooms with floors.
    """

    camera: RobotCamera | None = None
    """
    The camera the robot looks with, None for its default camera.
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

    named_world: NamedWorld = field(init=False)
    """
    What the names in the plan stand for before the current step.
    """

    location_identifier: str = field(init=False)
    """
    The room or place the last step was about, at first the room of the robot.
    """

    def __post_init__(self) -> None:
        """
        Start in the room of the robot.
        """
        self.named_world = NamedWorld(world=self.context.world)
        self.location_identifier = self.find_room_identifier(item=self.robot)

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
        Take a room or a place as the current location.

        :param identifier: The identifier of the room or the place.
        """
        self.location_identifier = identifier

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
