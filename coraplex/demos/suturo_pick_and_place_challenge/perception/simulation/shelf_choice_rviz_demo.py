"""
The HSR looks at the shelf layers of the cupboard from the top down and logs what stands
on each, then puts the milk from the dining table onto the layer that fits it best, in a
kinematic simulation followed in RViz2 on ``/semworld/viz_marker``. Run it from the
``suturo_pick_and_place_challenge`` folder, with ROS 2 sourced::

    python -m perception.simulation.shelf_choice_rviz_demo
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum
from pathlib import Path

import numpy as np
from coraplex.datastructures.enums import DetectionTechnique
from coraplex.demonstrations import RobotDemonstration
from coraplex.locations.locations import ReachabilityLocation
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import (
    KinematicallySimulatedPlanExecutor,
    PlanExecutor,
)
from coraplex.robot_plans.actions.composite.carrying import CarryAction
from coraplex.robot_plans.actions.composite.facing import FaceAndLookAtAction
from coraplex.robot_plans.actions.composite.transporting import (
    MoveAndPickUpAction,
    MoveAndPlaceAction,
)
from coraplex.robot_plans.actions.core.misc import DetectAction
from coraplex.robot_plans.actions.core.navigation import (
    FaceAtAction,
    LookAtAction,
    NavigateAction,
)
from coraplex.robot_plans.actions.core.placing import PlaceAction
from coraplex.robot_plans.actions.core.robot_body import (
    MoveTorsoAction,
    ParkArmsAction,
)
from cramph.composites import Parallel, Sequence
from cramph.context import ContextExtension, StatechartContext
from cramph.statechart import Statechart
from krrood.entity_query_language.factories import a, variable
from krrood.patterns.path_enumeration import PathEnumeration
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Pose,
    Pose2D,
)
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.predefined_maps.kitchen_environment import (
    KitchenEnvironment,
)
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Bowl,
    Cup,
    Cupboard,
    DiningTable,
    ShelfLayer,
)
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import FixedConnection
from semantic_digital_twin.world_description.world_entity import Body
from throw_trash_rviz_demo import FloorToTrashCanDemonstration

from perception.robot.shelf_ontology import (
    BreakfastCereal,
    BreakfastMilk,
    ShelfMatch,
    ShelfNeighbour,
    Soda,
)
from perception.robot.surfaces import (
    CupboardShelfLayer,
    HorizontalRegion,
    LocatedObject,
    ShelfContents,
    SurfaceView,
)

# %% the scene


class ResourceDirectory(PathEnumeration):
    """
    The folders of the coraplex resources the demo reads, found relative to this file.
    """

    OBJECTS = Path(__file__).resolve().parents[4] / "resources" / "objects"
    """
    The meshes of household objects.
    """


class SceneFile(PathEnumeration):
    """
    The meshes of the objects the demo adds to the kitchen.
    """

    MILK = ResourceDirectory.OBJECTS / "milk.stl"
    CEREAL = ResourceDirectory.OBJECTS / "breakfast_cereal.stl"
    SODA = ResourceDirectory.OBJECTS / "Static_CokeBottle.stl"
    BOWL = ResourceDirectory.OBJECTS / "bowl.stl"
    CUP = ResourceDirectory.OBJECTS / "jeroen_cup.stl"


class SceneBody(StrEnum):
    """
    The names of the bodies the demo adds to the kitchen.
    """

    CUPBOARD_SHELF_LAYER = "cupboard_shelf"
    """
    The beginning of the names of the shelf layers added to the cupboard, as the kitchen
    names its own.
    """

    MILK = "milk"
    CEREAL = "cereal"
    SODA = "soda"
    BOWL = "bowl"
    CUP = "cup"


@dataclass(kw_only=True)
class ObjectPlacement:
    """
    An object the demo adds to the kitchen, and where it stands.
    """

    annotation_type: type[IsGraspable]
    """
    The class of the object in the ontology.
    """

    body_name: SceneBody
    """
    The name of the object's body.
    """

    mesh_file: SceneFile
    """
    The mesh of the object.
    """

    surface_T_object: Pose2D
    """
    Where the object stands on its surface, relative to the surface's center.
    """


# %% the demonstration


@dataclass(kw_only=True)
class ShelfChoiceRvizDemonstration(RobotDemonstration):
    """
    The HSR looks at each shelf layer, see :meth:`perform_plan`, then takes the milk off
    the dining table and puts it onto the shelf layer :meth:`choose_shelf` finds. The
    plan of :meth:`build_statechart`, step by step::

        park the arm
        turn to and look at the milk, then detect it
        drive to where the milk can be reached, take it and lift it
        park the arm, so the milk is held close beside the robot
        turn towards the cupboard
        carry the milk to where the free spot of the chosen shelf layer can be
        reached from, and face it
        put the milk down there, let go of it and pull the hand back
        park the arm and lower the torso
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The robot of this demo: Toyota's HSR.
    """

    ros_node_name: str = "hsr_shelf_choice_rviz_demo"
    """
    Name of the ROS node the demo registers.
    """

    collision_avoidance: bool = True
    """
    Whether the robot keeps away from the furniture, from itself and from what it holds.
    """

    robot_teleports_instead_of_driving: bool = False
    """
    Whether a kinematic simulation puts the HSR at every pose it navigates to; off, so
    the drive can be watched.
    """

    real_time_factor: float | None = 1.0
    """
    Overrides the default of :attr:`RobotDemonstration.real_time_factor` with real time
    (1.0), so the HSR's drive can be followed in RViz.
    """

    robot_start: Pose2D = field(
        default_factory=lambda: Pose2D.from_xy_yaw(x=3.7, y=5.7, yaw=np.pi)
    )
    """
    Where the HSR stands before the plan begins, east of the dining table and facing it.
    """

    table_objects: list[ObjectPlacement] = field(
        default_factory=lambda: [
            ObjectPlacement(
                annotation_type=BreakfastMilk,
                body_name=SceneBody.MILK,
                mesh_file=SceneFile.MILK,
                surface_T_object=Pose2D.from_xy_yaw(x=0.25),
            )
        ]
    )
    """
    The objects standing on the dining table; the first is the one put into the
    cupboard.
    """

    shelf_objects: list[list[ObjectPlacement]] = field(
        default_factory=lambda: [
            [],
            [
                ObjectPlacement(
                    annotation_type=Bowl,
                    body_name=SceneBody.BOWL,
                    mesh_file=SceneFile.BOWL,
                    surface_T_object=Pose2D.from_xy_yaw(y=-0.2),
                ),
                ObjectPlacement(
                    annotation_type=Cup,
                    body_name=SceneBody.CUP,
                    mesh_file=SceneFile.CUP,
                    surface_T_object=Pose2D.from_xy_yaw(y=0.2),
                ),
            ],
            [
                ObjectPlacement(
                    annotation_type=BreakfastCereal,
                    body_name=SceneBody.CEREAL,
                    mesh_file=SceneFile.CEREAL,
                    surface_T_object=Pose2D.from_xy_yaw(y=0.2),
                )
            ],
            [
                ObjectPlacement(
                    annotation_type=Soda,
                    body_name=SceneBody.SODA,
                    mesh_file=SceneFile.SODA,
                    surface_T_object=Pose2D.from_xy_yaw(y=0.2),
                )
            ],
        ]
    )
    """
    The objects standing on each shelf layer of the cupboard, from the lowest layer up.
    """

    shelf_layer_views: list[SurfaceView] = field(
        default_factory=lambda: [layer.value for layer in CupboardShelfLayer]
    )
    """
    The shelf layers of the cupboard, as in the IKEA cupboard of the RoboCup lab.
    """

    cupboard_viewing_distance: float = 1.0
    """
    How far before the front edge of the shelf layers the robot's base stands to look at
    them, in meters.
    """

    look_height_above_surface: float = 0.1
    """
    How high above a shelf layer the robot looks, where the objects on it are, in
    meters.
    """

    objects_said_per_shelf: int = 3
    """
    How many of the objects on a shelf layer the robot names at most; it only counts the
    others.
    """

    place_depth: float = 0.15
    """
    How far behind the front edge of the shelf layer the milk is put down, in meters.
    """

    place_clearance: float = 0.01
    """
    How far above the shelf layer the bottom of the milk is when the hand lets go of it,
    in meters.
    """

    free_spot_candidates: int = 9
    """
    How many evenly spread spots across the shelf layer are compared to find where the
    stored object is put down.
    """

    neighbour_spacing: float = 0.15
    """
    How far across the shelf layer the stored object is put down from the objects on it
    at least, center to center, in meters.
    """

    place_yaw_candidates: int = 4
    """
    How many evenly spread turns of the stored object about the vertical are tried when
    putting it down, so that one suits the grasp it is held by.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(
            semantic_annotation_type=self.used_robot,
            localization_pose=self.robot_start.homogeneous_matrix,
        )

    def is_scene_populated(self, world: World) -> bool:
        return world.is_kinematic_structure_entity_in_world_by_name(SceneBody.MILK)

    def populate_scene(self, world: World) -> None:
        """
        Unlike :meth:`RobotDemonstration.populate_scene`, opens the cupboard's doors,
        puts its shelf layers at the heights of :attr:`shelf_layer_views`, adding the
        missing ones, and stands :attr:`table_objects` on the dining table and
        :attr:`shelf_objects` on the shelf layers.
        """
        cupboard = self.cupboard(world=world)
        for door in cupboard.doors:
            limits = door.root.parent_connection.dof.limits
            door.root.parent_connection.position = max(
                limits.lower.position, limits.upper.position, key=abs
            )
        shelf_layers = self.shelf_layers(cupboard=cupboard)
        with world.modify_world():
            for layer_index in range(len(shelf_layers), len(self.shelf_layer_views)):
                added_layer = ShelfLayer.create_with_new_body_in_world(
                    world=world,
                    name=f"{SceneBody.CUPBOARD_SHELF_LAYER}_{layer_index}",
                    world_root_T_self=cupboard.root.global_pose.homogeneous_matrix,
                    scale=shelf_layers[0].scale,
                )
                cupboard.add_object(added_layer)
                shelf_layers.append(added_layer)
        cupboard_center_height = float(cupboard.root.global_pose.z)
        with world.modify_world():
            for shelf_layer, height in zip(
                shelf_layers,
                sorted(
                    shelf_layer_view.height
                    for shelf_layer_view in self.shelf_layer_views
                ),
            ):
                world.remove_connection(shelf_layer.root.parent_connection)
                world.add_connection(
                    FixedConnection(
                        parent=cupboard.root,
                        child=shelf_layer.root,
                        parent_T_connection_expression=HomogeneousTransformationMatrix.from_xyz_rpy(
                            z=height - shelf_layer.scale.z / 2 - cupboard_center_height,
                            reference_frame=cupboard.root,
                        ),
                    )
                )

        [dining_table] = world.get_semantic_annotations_by_type(DiningTable)
        for placement in self.table_objects:
            self.stand_object_on_surface(placement=placement, surface=dining_table.root)
        for shelf_layer, objects in zip(
            self.shelf_layers(cupboard=cupboard), self.shelf_objects
        ):
            for placement in objects:
                self.stand_object_on_surface(
                    placement=placement, surface=shelf_layer.root
                )

    def stand_object_on_surface(
        self, *, placement: ObjectPlacement, surface: Body
    ) -> None:
        """
        Adds an object to the world, standing upright on ``surface``.

        :param placement: The object and where on ``surface`` it stands.
        :param surface: The top of the furniture the object stands on.
        """
        world = surface._world
        with world.modify_world():
            placed_object = placement.annotation_type.get_annotation_specification(
                name=placement.body_name,
                root_specification=BodySpecification.mesh(
                    placement.body_name, str(placement.mesh_file)
                ),
                parent_connection_specification=Connection6DoFSpecification(),
            ).spawn(world)
        surface_box = surface.collision.as_bounding_box_collection_in_frame(
            surface
        ).bounding_box()
        object_box = placed_object.root.collision.as_bounding_box_collection_in_frame(
            placed_object.root
        ).bounding_box()
        placed_object.root.parent_connection.origin = (
            surface.global_pose.homogeneous_matrix
            @ HomogeneousTransformationMatrix.from_xyz_rpy(
                x=placement.surface_T_object.x,
                y=placement.surface_T_object.y,
                z=surface_box.max_z - object_box.min_z,
                yaw=placement.surface_T_object.yaw,
            )
        )

    @staticmethod
    def cupboard(*, world: World) -> Cupboard:
        """
        :param world: The kitchen.
        :return: The cupboard with shelf layers the objects are put into.
        """
        [cupboard] = [
            cupboard
            for cupboard in world.get_semantic_annotations_by_type(Cupboard)
            if cupboard.get_objects_of_type(ShelfLayer)
        ]
        return cupboard

    @staticmethod
    def shelf_layers(*, cupboard: Cupboard) -> list[ShelfLayer]:
        """
        :param cupboard: The cupboard.
        :return: The shelf layers of ``cupboard``, from the lowest up.
        """
        return sorted(
            cupboard.get_objects_of_type(ShelfLayer),
            key=lambda shelf_layer: float(shelf_layer.root.global_pose.z),
        )

    def stored_object(self, *, world: World) -> IsGraspable:
        """
        :param world: The kitchen.
        :return: The object the robot puts into the cupboard.
        """
        stored_placement = self.table_objects[0]
        [stored_object] = [
            annotation
            for annotation in world.get_semantic_annotations_by_type(
                stored_placement.annotation_type
            )
            if annotation.name.name == stored_placement.body_name
        ]
        return stored_object

    def choose_shelf(self, *, world: World) -> ShelfMatch:
        """
        :param world: The kitchen, the stored object still on the dining table.
        :return: The shelf layer of the cupboard whose objects fit the stored object
            best, counted from the top.
        """
        stored_object = self.stored_object(world=world)
        shelf_layers_from_top = self.shelf_layers(cupboard=self.cupboard(world=world))[
            ::-1
        ]
        matches = []
        for shelf_number, shelf_layer in enumerate(shelf_layers_from_top, start=1):
            with world.modify_world():
                shelf_layer.infer_objects_on_surface()
            matches.append(
                ShelfMatch.from_neighbours(
                    shelf_number=shelf_number,
                    neighbours=[
                        ShelfNeighbour(
                            spoken_name=neighbour.name.name, category=type(neighbour)
                        )
                        for neighbour in shelf_layer.get_objects_of_type(IsGraspable)
                        if neighbour is not stored_object
                    ],
                    stored_category=type(stored_object),
                )
            )
        return ShelfMatch.select_best(matches=matches)

    def perform_plan(self, world: World) -> None:
        """
        Unlike :meth:`RobotDemonstration.perform_plan`, first drives before the
        cupboard, looks at each shelf layer from the top down and says what stands on
        it, then drives back to :attr:`robot_start` and performs the plan of
        :meth:`build_statechart`.
        """
        [hsrb] = world.get_semantic_annotations_by_type(self.used_robot)
        FloorToTrashCanDemonstration._let_robot_touch_the_floor(hsrb)
        self.execute_statechart(world, self.build_cupboard_approach_statechart)
        cupboard = self.cupboard(world=world)
        for shelf_number, (shelf_layer, shelf_layer_view) in enumerate(
            zip(
                self.shelf_layers(cupboard=cupboard)[::-1],
                sorted(
                    self.shelf_layer_views,
                    key=lambda viewed: viewed.height,
                    reverse=True,
                ),
            ),
            start=1,
        ):
            self.execute_statechart(
                world,
                lambda context, layer=shelf_layer, view=shelf_layer_view: (
                    self.build_shelf_look_statechart(
                        context=context, shelf_layer=layer, shelf_layer_view=view
                    )
                ),
            )
            self.say(
                sentence=ShelfContents(
                    shelf_number=shelf_number,
                    objects=self.locate_shelf_objects(shelf_layer=shelf_layer),
                ).describe(objects_said=self.objects_said_per_shelf)
            )
        self.execute_statechart(world, self.build_return_to_start_statechart)
        super().perform_plan(world)

    def build_return_to_start_statechart(
        self, context: StatechartContext
    ) -> Statechart:
        """
        :param context: The context the statechart runs in.
        :return: The statechart driving the robot back to :attr:`robot_start`, where
            the plan of :meth:`build_statechart` begins.
        """
        statechart = Statechart(context=context)
        statechart.add_node(
            node=NavigateAction(
                planar_goal_pose=Pose2D.from_xy_yaw(
                    x=self.robot_start.x,
                    y=self.robot_start.y,
                    yaw=self.robot_start.yaw,
                    reference_frame=context.world.root,
                )
            )
        )
        return statechart

    def build_cupboard_approach_statechart(
        self, context: StatechartContext
    ) -> Statechart:
        """
        :param context: The context the statechart runs in.
        :return: The statechart parking the arm and driving the robot
            :attr:`cupboard_viewing_distance` before the middle of the cupboard's shelf
            layers, facing them.
        """
        world = context.world
        hsrb = context.require_extension(extension_type=RobotAccess).robot
        [lowest_layer, *_] = self.shelf_layers(cupboard=self.cupboard(world=world))
        layer_box = lowest_layer.root.collision.as_bounding_box_collection_in_frame(
            lowest_layer.root
        ).bounding_box()
        viewing_pose = world.transform(
            Pose.from_xyz_rpy(
                x=layer_box.min_x - self.cupboard_viewing_distance,
                y=(layer_box.min_y + layer_box.max_y) / 2,
                reference_frame=lowest_layer.root,
            ),
            world.root,
        )
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    ParkArmsAction(arms=hsrb.all_arms),
                    NavigateAction(planar_goal_pose=Pose2D.from_pose(viewing_pose)),
                ]
            )
        )
        return statechart

    def build_shelf_look_statechart(
        self,
        *,
        context: StatechartContext,
        shelf_layer: ShelfLayer,
        shelf_layer_view: SurfaceView,
    ) -> Statechart:
        """
        :param context: The context the statechart runs in.
        :param shelf_layer: The shelf layer the robot looks at.
        :param shelf_layer_view: How the robot raises its torso to look at it.
        :return: The statechart moving the torso and looking at the middle of
            ``shelf_layer``, :attr:`look_height_above_surface` above it.
        """
        layer_box = shelf_layer.root.collision.as_bounding_box_collection_in_frame(
            shelf_layer.root
        ).bounding_box()
        statechart = Statechart(context=context)
        statechart.add_node(
            node=shelf_layer_view.create_look_action(
                look_target=Pose.from_xyz_rpy(
                    x=(layer_box.min_x + layer_box.max_x) / 2,
                    y=(layer_box.min_y + layer_box.max_y) / 2,
                    z=layer_box.max_z + self.look_height_above_surface,
                    reference_frame=shelf_layer.root,
                )
            )
        )
        return statechart

    def locate_shelf_objects(self, *, shelf_layer: ShelfLayer) -> list[LocatedObject]:
        """
        :param shelf_layer: The shelf layer the robot stands before.
        :return: The objects on ``shelf_layer``, from left to right as the robot sees
            them, each with the third of the shelf layer it stands in.
        """
        world = shelf_layer._world
        [hsrb] = world.get_semantic_annotations_by_type(self.used_robot)
        with world.modify_world():
            shelf_layer.infer_objects_on_surface()
        layer_box = shelf_layer.root.collision.as_bounding_box_collection_in_frame(
            shelf_layer.root
        ).bounding_box()
        leftward_offsets = {
            shelf_object.name.name: float(
                world.transform(shelf_object.root.global_pose, hsrb.root).y
            )
            for shelf_object in shelf_layer.get_objects_of_type(IsGraspable)
        }
        return [
            LocatedObject(
                class_name=object_name,
                region=HorizontalRegion.from_leftward_offset(
                    leftward_offset=leftward_offset,
                    width=layer_box.max_y - layer_box.min_y,
                ),
            )
            for object_name, leftward_offset in sorted(
                leftward_offsets.items(), key=lambda item: item[1], reverse=True
            )
        ]

    def say(self, *, sentence: str) -> None:
        """
        Logs what the robot would say, as the simulated robot has no voice.

        :param sentence: What the robot says.
        """
        self.ros_node.get_logger().info(sentence)

    def build_context_extensions(self, world: World) -> list[ContextExtension]:
        return [
            RobotAccess(
                robot=world.get_semantic_annotations_by_type(self.used_robot)[0]
            )
        ]

    def build_statechart(self, context: StatechartContext) -> Statechart:
        world = context.world
        hsrb = context.require_extension(extension_type=RobotAccess).robot
        [arm] = hsrb.all_arms
        stored_object = self.stored_object(world=world)
        choice = self.choose_shelf(world=world)
        self.say(
            sentence=choice.explain_choice(stored_spoken_name=stored_object.name.name)
        )
        place_poses = self.compute_place_poses(
            shelf_layer=self.shelf_layers(cupboard=self.cupboard(world=world))[
                -choice.shelf_number
            ],
            stored_object=stored_object,
        )
        FloorToTrashCanDemonstration._let_wrist_touch_the_object(
            arm, stored_object.root
        )

        stored_object_pose = Pose(reference_frame=stored_object.root)
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    ParkArmsAction(arms=hsrb.all_arms),
                    FaceAndLookAtAction(
                        face_at=FaceAtAction(look_target=stored_object_pose),
                        look_at=LookAtAction(look_target=stored_object_pose),
                    ),
                    DetectAction(
                        technique=DetectionTechnique.TYPES,
                        object_sem_annotation=type(stored_object),
                    ),
                    MoveAndPickUpAction.from_graspable_by_closest_grasps(
                        graspable=stored_object, arm=arm, context=context
                    ),
                    ParkArmsAction(arms=hsrb.all_arms),
                    FaceAtAction(look_target=place_poses[0]),
                    a(MoveAndPlaceAction)(
                        carry=a(CarryAction)(
                            navigate=a(NavigateAction)(
                                planar_goal_pose=variable(
                                    Pose2D,
                                    domain=ReachabilityLocation(
                                        target_pose=place_poses[0],
                                        arm=arm,
                                        context=context,
                                    ),
                                )
                            ),
                            holding_arms=[arm],
                        ),
                        face_and_look_at=a(FaceAndLookAtAction)(
                            face_at=a(FaceAtAction)(look_target=place_poses[0]),
                            look_at=a(LookAtAction)(look_target=place_poses[0]),
                        ),
                        place=a(PlaceAction)(
                            arm=arm,
                            graspable=stored_object,
                            goal_pose=variable(Pose, domain=place_poses),
                        ),
                    ),
                    Parallel(
                        nodes=[
                            ParkArmsAction(arms=hsrb.all_arms),
                            MoveTorsoAction(torso_state=TorsoState.LOW),
                        ]
                    ),
                ]
            )
        )
        return statechart

    def compute_place_poses(
        self, *, shelf_layer: ShelfLayer, stored_object: IsGraspable
    ) -> list[Pose]:
        """
        :param shelf_layer: The shelf layer the object is put onto.
        :param stored_object: The object put onto ``shelf_layer``.
        :return: Where the object may be when the hand lets go of it: upright,
            :attr:`place_depth` behind the front edge of ``shelf_layer``, at the spot
            across it closest to its middle that keeps :attr:`neighbour_spacing` from
            its objects, its bottom :attr:`place_clearance`
            above it, turned by each of :attr:`place_yaw_candidates` evenly spread
            angles, so that one of them suits the grasp the object is held by.
        """
        layer = shelf_layer.root
        layer_box = layer.collision.as_bounding_box_collection_in_frame(
            layer
        ).bounding_box()
        object_box = stored_object.root.collision.as_bounding_box_collection_in_frame(
            stored_object.root
        ).bounding_box()
        object_half_width = (object_box.max_y - object_box.min_y) / 2
        candidate_ys = np.linspace(
            layer_box.min_y + object_half_width,
            layer_box.max_y - object_half_width,
            self.free_spot_candidates,
        )
        neighbour_ys = [
            float(layer._world.transform(neighbour.root.global_pose, layer).y)
            for neighbour in shelf_layer.get_objects_of_type(IsGraspable)
            if neighbour is not stored_object
        ]
        free_y = min(
            (
                candidate_y
                for candidate_y in candidate_ys
                if all(
                    abs(candidate_y - neighbour_y) >= self.neighbour_spacing
                    for neighbour_y in neighbour_ys
                )
            ),
            key=abs,
        )
        return [
            layer.global_pose.homogeneous_matrix
            @ Pose.from_xyz_rpy(
                x=layer_box.min_x + self.place_depth,
                y=free_y,
                z=layer_box.max_z + self.place_clearance - object_box.min_z,
                yaw=yaw,
                reference_frame=layer,
            )
            for yaw in np.linspace(
                0, 2 * np.pi, self.place_yaw_candidates, endpoint=False
            )
        ]


# %% running it


def main(
    executor_type: type[PlanExecutor] = KinematicallySimulatedPlanExecutor,
) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :return: The world the milk was carried in.
    """
    return ShelfChoiceRvizDemonstration(executor_type=executor_type).run()


if __name__ == "__main__":
    main()
