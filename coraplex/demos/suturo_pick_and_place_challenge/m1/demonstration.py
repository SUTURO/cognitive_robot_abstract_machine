"""
The high-level plan of the pick-and-place demonstration of milestone 1: where the robot
drives, what it says, and in which order it handles the objects.

What it sees comes from :class:`~m1.robot_perception.Perception`, how it picks up and
places objects from :class:`~m1.manipulation.Manipulation`.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from datetime import timedelta
from enum import StrEnum

import numpy as np

from coraplex.demonstrations import RobotDemonstration
from coraplex.perception import RoboKudoQuerying
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import PhysicallySimulatedPlanExecutor
from coraplex.robot_plans.actions.core.navigation import (
    LookAtAction,
    PathPlanningNavigateAction,
)
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction, ParkArmsAction
from coraplex.robot_plans.actions.core.speech import TalkAction
from cramph.composites import Sequence
from cramph.statechart import Statechart
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Pose3Dimensional,
)
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.predefined_maps.kitchen_environment import KitchenEnvironment
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.semantic_annotations import Door, Floor
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from typing_extensions import TYPE_CHECKING

from m1.manipulation import ArmManipulation, Manipulation, PlacementTarget
from m1.viewer_captions import ViewerCaptions
from m1.robot_perception import (
    CameraPerception,
    Perception,
    ShelfLayerChoice,
    ShelfLayerContents,
    WorldModelPerception,
)
from m1.scene import ChallengeObject, HasKitchenScene, KitchenFurniture, KitchenScene
from m1.stations import Station

if TYPE_CHECKING:
    from coraplex.plans.executors import PlanExecutor
    from cramph.context import ContextExtension, StatechartContext
    from cramph.node import StatechartNode
    from krrood.entity_query_language.query.match import Match
    from semantic_digital_twin.robots.robot_parts import AbstractRobot, Arm
    from semantic_digital_twin.semantic_annotations.mixins import HasRootBody
    from semantic_digital_twin.world import World

# %% what the robot says


class Announcement(StrEnum):
    """
    What the robot says, with the spoken names of the object and the furniture it is
    about left open.
    """

    DRIVING = "I will drive to the {furniture}."
    PICKING_UP = "I will pick up the {object} from the {furniture}."
    LEAVING_OUT = "I did not see the {object} on the {furniture}, so I will go on."
    PLACING = "I will put the {object} on the {furniture}."
    PLACING_NEXT_TO = (
        "I will put the {object} on the {furniture}, next to the {neighbour}."
    )
    THROWING_AWAY = "I will throw the {object} into the {furniture}."
    PLACING_INTO = "I will put the {object} into the {furniture}."
    ASKING_TO_OPEN = (
        "Please open the {furniture} completely and pull out the rack for me."
    )


# %% what the robot does with the objects


@dataclass(kw_only=True)
class ObjectTransport:
    """
    An object the robot takes from one station to another.
    """

    transported_object: ChallengeObject
    """
    The object the robot takes.
    """

    source: Station
    """
    Where the robot picks the object up.
    """

    destination: Station | None
    """
    Where the robot sets the object down; ``None`` if it keeps holding it.
    """

    neighbour: ChallengeObject | None = None
    """
    The object at :attr:`destination` the object is set down next to, if any and if it
    stands there.
    """

    def describe_placing(self, *, neighbour: ChallengeObject | None) -> str:
        """
        :param neighbour: The object the object is set down next to, if any.
        :return: What the robot says right before it sets the object down at
            :attr:`destination`.
        """
        announcement = Announcement.PLACING
        if self.destination is Station.TRASH_CAN:
            announcement = Announcement.THROWING_AWAY
        if neighbour is not None:
            announcement = Announcement.PLACING_NEXT_TO
        return announcement.format(
            object=self.transported_object.spoken_name,
            furniture=self.destination.value.furniture.spoken_name,
            neighbour="" if neighbour is None else neighbour.spoken_name,
        )


# %% the demonstration


@dataclass(kw_only=True)
class PickAndPlaceDemonstration(HasKitchenScene, RobotDemonstration):
    """
    The HSR starts at the dining table, carries out :attr:`transports` one after the
    other, then picks up the dishwasher tab and asks for the dishwasher to be opened.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The robot that handles the objects.
    """

    ros_node_name: str = "hsr_pick_and_place_m1_demo"
    """
    Name of the node this demonstration registers.
    """

    executor_type: type[PlanExecutor] = PhysicallySimulatedPlanExecutor
    """
    The executor running the plan, which by default performs it in MuJoCo.
    """

    collision_avoidance: bool = True
    """
    Whether collision avoidance is added to every motion state chart of this run.
    """

    robot_start: HomogeneousTransformationMatrix3Dimensional = field(
        default_factory=lambda: (
            HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(x=0, y=0)
        )
    )
    """
    Where the HSR stands before the plan begins.
    """

    obstacle_clearance: float = 0.3
    """
    How much further than its base radius the HSR keeps away from furniture and walls,
    in meters, along its whole drive, so that its parked arm passes them too.
    """

    scene: KitchenScene = field(default_factory=KitchenScene.create_challenge_setup)
    """
    The kitchen as the challenge sets it up.
    """

    transports: list[ObjectTransport] = field(
        default_factory=lambda: [
            ObjectTransport(
                transported_object=ChallengeObject.FANTA,
                source=Station.DINING_TABLE,
                destination=Station.CUPBOARD,
                neighbour=ChallengeObject.COLA,
            ),
            ObjectTransport(
                transported_object=ChallengeObject.SOUP,
                source=Station.DINING_TABLE,
                destination=Station.CUPBOARD,
            ),
            ObjectTransport(
                transported_object=ChallengeObject.CHIPS,
                source=Station.DINING_TABLE,
                destination=Station.TRASH_CAN,
            ),
            ObjectTransport(
                transported_object=ChallengeObject.CEREAL,
                source=Station.SMALL_TABLE,
                destination=Station.DINING_TABLE,
            ),
            ObjectTransport(
                transported_object=ChallengeObject.MILK,
                source=Station.SMALL_TABLE,
                destination=Station.DINING_TABLE,
                neighbour=ChallengeObject.CEREAL,
            ),
        ]
    )
    """
    What the robot does with the objects on the tables, in this order.
    """

    dishwasher_tab_transport: ObjectTransport | None = field(
        default_factory=lambda: ObjectTransport(
            transported_object=ChallengeObject.DISHWASHER_TAB,
            source=Station.SMALL_TABLE,
            destination=None,
        )
    )
    """
    The dishwasher tab the robot picks up and holds while it asks for the dishwasher to
    be opened; None leaves out the tab and the dishwasher.
    """

    dishwasher_opening_time: timedelta = timedelta(seconds=10)
    """
    How long the robot waits for somebody to open the dishwasher after asking for it.
    """

    look_height_above_surface: float = 0.1
    """
    How high above a table top or shelf layer the robot looks, where the objects on it
    are, in meters.
    """

    station_arrival_threshold: float = 0.1
    """
    How far the base may be from a station it drives to, in meters and in radians, to
    count as arrived.
    """

    captions: ViewerCaptions | None = field(default=None, init=False)
    """
    The object labels and the caption of what the HSR says in the viewer of a simulated
    run, or None without a viewer.
    """

    # %% the world

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(
            semantic_annotation_type=self.used_robot,
            odometry_T_robot_start=self.robot_start,
        )

    def acquire_world(self) -> World:
        """
        Obtain the world as
        :meth:`~coraplex.demonstrations.RobotDemonstration.acquire_world` does, in which
        the whole HSR may touch the kitchen's floors.
        """
        world = super().acquire_world()
        [robot] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.used_robot
        )
        with world.modify_world():
            world.collision_manager.add_ignore_collision_rule(
                rule=AllowCollisionBetweenGroups(
                    body_group_a=robot.bodies_with_collision,
                    body_group_b=[
                        floor.root
                        for floor in world.get_semantic_annotations_by_type(
                            semantic_annotation_type=Floor
                        )
                    ],
                )
            )
        return world

    def build_context_extensions(self, *, world: World) -> list[ContextExtension]:
        [robot] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.used_robot
        )
        return [RobotAccess(robot=robot)]

    # %% the parts of the others

    def create_perception(self, *, world: World) -> Perception:
        """
        :param world: The world the plan is performed in.
        :return: The world model in a simulated run, where nothing can be seen, and the
            robot's head camera with RoboKudo otherwise.
        """
        if self.runs_in_simulation:
            return WorldModelPerception(world=world)
        [robot] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.used_robot
        )
        return CameraPerception(
            world=world,
            querying=RoboKudoQuerying(ros_node=self.ros_node),
            robot_base=robot.root,
        )

    def create_manipulation(self, *, world: World) -> Manipulation:
        """
        :param world: The world the plan is performed in.
        :return: How the robot picks up and places objects.
        """
        [robot] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.used_robot
        )
        return ArmManipulation(robot=robot, scene=self.scene)

    # %% the plan

    def build_statechart(self, *, context: StatechartContext) -> Statechart:
        """
        Lower the torso and park the arm, the first part of the plan
        :meth:`perform_plan` performs.
        """
        robot = context.require_extension(extension_type=RobotAccess).robot
        return self.build_sequence_statechart(
            context=context,
            steps=[
                MoveTorsoAction(torso_state=TorsoState.LOW),
                ParkArmsAction(arms=robot.all_arms),
            ],
        )

    def replace_joints_with_fixed_connections(self, *, world: World) -> None:
        """
        Like :meth:`~coraplex.demonstrations.RobotDemonstration.replace_joints_with_fixe
        d_connections`, but keeps the hinge of the dishwasher door, which the plan
        opens.
        """
        [door] = world.get_semantic_annotation_by_name(
            name=KitchenFurniture.DISHWASHER
        ).doors
        hinge = door.root.parent_connection
        super().replace_joints_with_fixed_connections(world=world)
        with world.modify_world():
            world.remove_connection(connection=door.root.parent_connection)
            world.add_degree_of_freedom(dof=hinge.raw_dof)
            world.add_connection(connection=hinge)

    def perform_plan(self, *, world: World) -> None:
        """
        Does what :meth:`~coraplex.demonstrations.RobotDemonstration.perform_plan` does,
        shows :attr:`captions` in the viewer, then carries out :attr:`transports` and,
        unless it is None, :attr:`dishwasher_tab_transport` and asks for the dishwasher
        to be opened.
        """
        super().perform_plan(world=world)
        if self.simulation is not None and not self.headless:
            self.captions = ViewerCaptions(viewer=self.simulation.simulator.renderer)
            self.captions.start()
        run = PlanRun(
            demonstration=self,
            world=world,
            perception=self.create_perception(world=world),
            manipulation=self.create_manipulation(world=world),
        )
        for transport in self.transports:
            run.transport_object(transport=transport)
        if self.dishwasher_tab_transport is None:
            return
        run.transport_object(transport=self.dishwasher_tab_transport)
        run.ask_to_open_dishwasher()
        run.open_dishwasher_door()
        run.place_object(
            transport=self.dishwasher_tab_transport,
            support=run.find_dishwasher_door(),
            sentence=Announcement.PLACING_INTO.format(
                object=self.dishwasher_tab_transport.transported_object.spoken_name,
                furniture=KitchenFurniture.DISHWASHER.spoken_name,
            ),
        )

    @staticmethod
    def build_sequence_statechart(
        *, context: StatechartContext, steps: list[StatechartNode | Match]
    ) -> Statechart:
        """
        :param context: The context the statechart runs in.
        :param steps: The steps of the statechart.
        :return: A statechart running ``steps`` one after the other.
        """
        statechart = Statechart(context=context)
        statechart.add_node(node=Sequence(nodes=steps))
        return statechart


@dataclass(kw_only=True)
class PlanRun:
    """
    One run of the plan of a :class:`PickAndPlaceDemonstration` in its world.
    """

    demonstration: PickAndPlaceDemonstration
    """
    The demonstration whose plan is performed.
    """

    world: World
    """
    The world the plan is performed in.
    """

    perception: Perception
    """
    What the robot sees through.
    """

    manipulation: Manipulation
    """
    How the robot picks up and places objects.
    """

    object_supports: dict[ChallengeObject, HasRootBody] = field(default_factory=dict)
    """
    What each object the robot set down, or saw in the cupboard, stands on.
    """

    first_seen_objects: dict[HasRootBody, list[ChallengeObject]] = field(
        default_factory=dict
    )
    """
    The objects the robot saw on each surface the first time it looked at it.
    """

    @property
    def arm(self) -> Arm:
        """
        The only arm of the robot.
        """
        [robot] = self.world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.demonstration.used_robot
        )
        [arm] = robot.all_arms
        return arm

    def transport_object(self, *, transport: ObjectTransport) -> None:
        """
        Picks an object up and sets it down at its destination, if it has one.

        An object the robot does not see where it should stand is left out.

        :param transport: The object, where it stands and where it goes.
        """
        if not self.pick_up_object(transport=transport) or (
            transport.destination is None
        ):
            return
        self.drive_to_station(station=transport.destination)
        if transport.destination is Station.CUPBOARD:
            choice = self.choose_shelf_layer(transport=transport)
            self.place_object(
                transport=transport, support=choice.layer, sentence=choice.description
            )
            return
        furniture = self.world.get_semantic_annotation_by_name(
            name=transport.destination.value.furniture
        )
        self.place_object(
            transport=transport,
            support=furniture,
            sentence=transport.describe_placing(
                neighbour=self.find_neighbour(transport=transport, support=furniture)
            ),
        )

    def place_object(
        self, *, transport: ObjectTransport, support: HasRootBody, sentence: str
    ) -> None:
        """
        Says ``sentence`` and sets the held object down, next to its neighbour if that
        stands on ``support``.

        :param transport: The object the robot holds, the robot standing at its
            destination.
        :param support: What the object is set down on.
        :param sentence: What the robot says right before.
        """
        neighbour = self.find_neighbour(transport=transport, support=support)
        target = PlacementTarget(
            support=support,
            neighbour=(
                None
                if neighbour is None
                else self.world.get_semantic_annotation_by_name(name=neighbour)
            ),
        )
        self.run_steps(
            steps=[
                TalkAction(sentence=sentence),
                *self.manipulation.create_placing_steps(
                    held_object=self.world.get_semantic_annotation_by_name(
                        name=transport.transported_object
                    ),
                    target=target,
                    arm=self.arm,
                ),
            ]
        )
        self.object_supports[transport.transported_object] = support

    def pick_up_object(self, *, transport: ObjectTransport) -> bool:
        """
        Picks the object up if the robot sees it, and says whether it does.

        :param transport: The object and where it stands.
        :return: Whether the robot saw the object and picked it up.
        """
        is_seen = self.look_for_object(transport=transport)
        announcement = Announcement.PICKING_UP if is_seen else Announcement.LEAVING_OUT
        talking = TalkAction(
            sentence=announcement.format(
                object=transport.transported_object.spoken_name,
                furniture=transport.source.value.furniture.spoken_name,
            )
        )
        if not is_seen:
            self.run_steps(steps=[talking])
            return False
        self.run_steps(
            steps=[
                talking,
                *self.manipulation.create_picking_up_steps(
                    picked_object=self.world.get_semantic_annotation_by_name(
                        name=transport.transported_object
                    ),
                    support=self.world.get_semantic_annotation_by_name(
                        name=transport.source.value.furniture
                    ),
                    arm=self.arm,
                ),
            ]
        )
        return True

    def look_for_object(self, *, transport: ObjectTransport) -> bool:
        """
        Drives to where the object should stand and looks there, unless the robot
        already missed the object the first time it looked.

        :param transport: The object and where it should stand.
        :return: Whether the robot sees the object.
        """
        approach = transport.source.value
        surface = self.world.get_semantic_annotation_by_name(name=approach.furniture)
        if (
            surface in self.first_seen_objects
            and transport.transported_object not in self.first_seen_objects[surface]
        ):
            return False
        self.drive_to_station(station=transport.source)
        return transport.transported_object in self.look_at_surface(
            surface=surface, torso_state=approach.viewing_torso_state
        )

    def choose_shelf_layer(self, *, transport: ObjectTransport) -> ShelfLayerChoice:
        """
        Looks at every shelf layer of the cupboard, from the top down.

        :param transport: An object that goes into the cupboard, the robot standing
            there.
        :return: The shelf layer the perception chooses for the object, and why.
        """
        scene = self.demonstration.scene
        layers_from_top = reversed(
            list(
                zip(scene.find_shelf_layers(world=self.world), scene.shelf_layer_views)
            )
        )
        layer_contents = [
            ShelfLayerContents(
                layer=layer,
                seen_objects=self.look_at_surface(
                    surface=layer, torso_state=view.torso_state
                ),
            )
            for layer, view in layers_from_top
        ]
        for contents in layer_contents:
            self.object_supports |= dict.fromkeys(contents.seen_objects, contents.layer)
        return self.perception.choose_shelf_layer(
            stored_object=transport.transported_object, layer_contents=layer_contents
        )

    def find_neighbour(
        self, *, transport: ObjectTransport, support: HasRootBody
    ) -> ChallengeObject | None:
        """
        :param transport: An object with a destination.
        :param support: What the object is set down on.
        :return: The neighbour ``transport`` asks for if it stands on ``support``, else
            ``None``.
        """
        if transport.neighbour is None or (
            self.object_supports.get(transport.neighbour) is not support
        ):
            return None
        return transport.neighbour

    def ask_to_open_dishwasher(self) -> None:
        """
        Drives before the dishwasher, asks for it to be opened and waits for
        :attr:`PickAndPlaceDemonstration.dishwasher_opening_time`.
        """
        self.drive_to_station(station=Station.DISHWASHER)
        self.run_steps(
            steps=[
                TalkAction(
                    sentence=Announcement.ASKING_TO_OPEN.format(
                        furniture=Station.DISHWASHER.value.furniture.spoken_name
                    )
                )
            ]
        )
        time.sleep(self.demonstration.dishwasher_opening_time.total_seconds())

    def find_dishwasher_door(self) -> Door:
        """
        :return: The door of the dishwasher.
        """
        [door] = self.world.get_semantic_annotation_by_name(
            name=KitchenFurniture.DISHWASHER
        ).doors
        return door

    def open_dishwasher_door(self) -> None:
        """
        Opens the dishwasher door as far as its hinge allows, standing in for the person
        asked to open it.
        """
        hinge = self.find_dishwasher_door().root.parent_connection
        hinge.position = hinge.raw_dof.limits.upper.position

    def drive_to_station(self, *, station: Station) -> None:
        """
        Says where the robot drives and drives there around the furniture, its torso
        low.

        :param station: Where the robot drives.
        """
        self.run_steps(
            steps=[
                TalkAction(
                    sentence=Announcement.DRIVING.format(
                        furniture=station.value.furniture.spoken_name
                    )
                ),
                MoveTorsoAction(torso_state=TorsoState.LOW),
                PathPlanningNavigateAction(
                    planar_goal_pose=station.value.compute_standing_pose(
                        world=self.world
                    ),
                    obstacle_clearance=self.demonstration.obstacle_clearance,
                    position_threshold=self.demonstration.station_arrival_threshold,
                    orientation_threshold=self.demonstration.station_arrival_threshold,
                ),
            ]
        )

    def look_at_surface(
        self, *, surface: HasRootBody, torso_state: TorsoState
    ) -> list[ChallengeObject]:
        """
        Looks at ``surface``, and says what stands there if it is the first time.

        :param surface: The table or shelf layer the robot looks at.
        :param torso_state: How far the robot raises its torso for it.
        :return: The objects the robot sees on ``surface``.
        """
        box = surface.root.collision.bounding_box_collection_in_frame(
            reference_frame=self.world.root
        ).bounding_box()
        self.run_steps(
            steps=[
                MoveTorsoAction(torso_state=torso_state),
                LookAtAction(
                    look_target=Pose3Dimensional.from_xyz_rpy(
                        x=(box.min_x + box.max_x) / 2,
                        y=(box.min_y + box.max_y) / 2,
                        z=box.max_z + self.demonstration.look_height_above_surface,
                        reference_frame=self.world.root,
                    )
                ),
            ]
        )
        observation = self.perception.see_objects(surface=surface)
        if surface not in self.first_seen_objects:
            self.first_seen_objects[surface] = observation.seen_objects
            self.run_steps(steps=[TalkAction(sentence=observation.description)])
        return observation.seen_objects

    def run_steps(self, *, steps: list[StatechartNode | Match]) -> None:
        """
        Runs ``steps`` one after the other as one statechart, showing what the robot
        says in :attr:`PickAndPlaceDemonstration.captions`.

        :param steps: The steps to run, at least one.
        """
        if self.demonstration.captions is not None:
            for step in steps:
                if isinstance(step, TalkAction):
                    self.demonstration.captions.show_sentence(sentence=step.sentence)
        self.demonstration.execute_statechart(
            world=self.world,
            build_statechart=lambda context: (
                self.demonstration.build_sequence_statechart(
                    context=context, steps=steps
                )
            ),
        )


# %% running the demonstration


def main(
    *,
    executor_type: type[PlanExecutor],
    collision_avoidance: bool = True,
    headless: bool = False,
) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :param collision_avoidance: Whether the statechart avoids collisions.
    :param headless: Whether the physics runs without a viewer.
    :return: The world the HSR handled the objects in.
    """
    return PickAndPlaceDemonstration(
        executor_type=executor_type,
        collision_avoidance=collision_avoidance,
        headless=headless,
        scene_joints_movable=False,
    ).run()
