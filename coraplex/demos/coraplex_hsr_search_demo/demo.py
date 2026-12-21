"""
The HSR searches a room of the kitchen environment for an object, seeing through
RoboKudo and its simulated head camera, prints the surface it found the object on, and
picks the object up.

Run it from this folder::

    python demo.py
"""

# %% import
from __future__ import annotations

from dataclasses import dataclass, field
from datetime import timedelta
from enum import StrEnum
from pathlib import Path

import numpy

from coraplex.demonstrations import RobotDemonstration
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import ForwardDrivingPlanExecutor, PlanExecutor
from coraplex.plans.plan_transformation import PlanRewriting
from coraplex.robot_plans.actions.composite.searching import SearchRoomAction
from coraplex.robot_plans.actions.composite.transporting import MoveAndPickUpAction
from coraplex.robot_plans.actions.core.robot_body import ParkArmsAction
from coraplex.robot_plans.plan_transformations import (
    DetectWithRoboKudo,
    GetReadyToDriveToPickUp,
    LiftHandAboveSupportBeforePickUp,
)
from cramph.composites import Sequence
from cramph.context import ContextExtension, StatechartContext
from cramph.statechart import Statechart
from cramph.threaded_nodes import FunctionCall
from krrood.patterns.called_positionally import called_positionally
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from robokudo.analysis_engine_process import AnalysisEngineModule, AnalysisEngineProcess
from robokudo.io.simulated_camera import RoboKudoSimulatedPerception
from semantic_digital_twin.predefined_maps.kitchen_environment import KitchenEnvironment
from semantic_digital_twin.reasoning.queries import annotation_class_by_label
from semantic_digital_twin.robots.hsrb import HSRB, HSRBHeadRGBDCamera
from semantic_digital_twin.robots.robot_parts import AbstractRobot, RobotCamera
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Bowl,
    Cereal,
    Milk,
)
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.adapters.package_resolver import (
    CompositePathResolver,
    PackageUriResolver,
    SearchPathFileResolver,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.semantic_annotations import (
    SemanticAnnotationWithRootSpecification,
)
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.world_entity import SemanticAnnotation

# %% the scene


class SceneFile(StrEnum):
    """
    The meshes of the objects in the scene, under the coraplex resources or in a ROS
    package.
    """

    BOWL = "package://iai_objects/objects/bowl.stl"
    """
    A bowl.
    """

    MILK = "objects/milk_carton.glb"
    """
    A milk carton with a print, by which RoboKudo tells it from other boxes.
    """

    CEREAL = "objects/cereal_box.glb"
    """
    A box of corn flakes with a print, by which RoboKudo tells it from other boxes.
    """

    @property
    def path(self) -> str:
        """
        :return: Where the mesh is read from.
        """
        return CompositePathResolver(
            resolvers=[
                SearchPathFileResolver(
                    root_directories=[
                        str(Path(__file__).resolve().parents[2] / "resources")
                    ]
                ),
                PackageUriResolver(),
            ]
        ).resolve(uri=self.value)

    def object_specification(
        self, *, annotation_type: type[SemanticAnnotation]
    ) -> SemanticAnnotationWithRootSpecification:
        """
        :param annotation_type: The kind of the object.
        :return: The specification of a loose object of the kind with this mesh, named
            after the member.
        """
        name = self.name.lower()
        return annotation_type.get_annotation_specification(
            name=name,
            root_specification=BodySpecification.mesh(
                name=name,
                filename=self.path,
                connection_specification=Connection6DoFSpecification(),
            ),
        )


# %% the demonstration


@dataclass(kw_only=True)
class SearchDemonstration(RobotDemonstration):
    """
    The HSR parks its arm and searches the open surfaces of a room for an object, the
    nearest first, until it sees the object on one of them, then picks the object up.
    """

    object_name: str = "milk"
    """
    The object to search for, as a person names it.
    """

    room_name: str = "kitchen"
    """
    The room to search, as a person names it.
    """

    camera_type: type[RobotCamera] = HSRBHeadRGBDCamera
    """
    The camera used by the search and RoboKudo.
    """

    pick_up_free_floor_clearance: float = 0.1
    """
    How much further than its radius the base keeps away from the furniture where it
    stands to pick the object up, in meters.
    """

    search_obstacle_clearance: float = 0.25
    """
    How much further than its radius the base keeps away from obstacles on its way to
    and where it stands at each surface it searches, in meters.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The HSR used for the demonstration.
    """

    ros_node_name: str = "hsr_search_demo"
    """
    The ROS node publishing the simulated camera.
    """

    executor_type: type[PlanExecutor] = ForwardDrivingPlanExecutor
    """
    The executor that performs the plan in simulation, driving the base the way it
    faces.
    """

    scene_joints_movable: bool = False
    """
    Whether the doors and drawers of the kitchen can move.
    """

    robot_start: HomogeneousTransformationMatrix3Dimensional = field(
        default_factory=lambda: (
            HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=1.6, y=2.0, yaw=numpy.pi / 2
            )
        )
    )
    """
    Where the HSR starts: in the living room.
    """

    objects: dict[str, SemanticAnnotationWithRootSpecification] = field(
        default_factory=lambda: {
            "coffee_table": SceneFile.BOWL.object_specification(annotation_type=Bowl),
            "counter_top": SceneFile.MILK.object_specification(annotation_type=Milk),
            "desk": SceneFile.CEREAL.object_specification(annotation_type=Cereal),
        }
    )
    """
    The objects in the scene, by the name of the surface each stands in the middle of.
    """

    search: SearchRoomAction | None = field(init=False, default=None)
    """
    The search of the last run, None before the first.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(
            semantic_annotation_type=self.used_robot,
            odometry_T_robot_start=self.robot_start,
        )

    @called_positionally
    def is_scene_populated(self, world: World) -> bool:
        return all(
            world.is_kinematic_structure_entity_in_world_by_name(
                name=specification.root_specification.name
            )
            for specification in self.objects.values()
        )

    @called_positionally
    def populate_scene(self, world: World) -> None:
        """
        Stand each of :attr:`objects` in the middle of its surface.

        :param world: The world to add the objects to.
        """
        for surface_name, specification in self.objects.items():
            placed = specification.spawn(world=world)
            surface_box, object_box = [
                body.collision.bounding_box_collection_in_frame(
                    reference_frame=frame
                ).bounding_box()
                for body, frame in (
                    (world.get_body_by_name(name=surface_name), world.root),
                    (placed.root, placed.root),
                )
            ]
            placed.root.parent_connection.origin = (
                HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    x=surface_box.center.x,
                    y=surface_box.center.y,
                    z=surface_box.max_z - object_box.min_z,
                    reference_frame=world.root,
                )
            )

    @called_positionally
    def build_context_extensions(self, world: World) -> list[ContextExtension]:
        extensions = [
            RobotAccess(
                robot=world.get_semantic_annotations_by_type(
                    semantic_annotation_type=self.used_robot
                )[0]
            )
        ]
        transformations = [
            GetReadyToDriveToPickUp(),
            LiftHandAboveSupportBeforePickUp(),
        ]
        if self.simulated_perception is not None:
            transformations.append(DetectWithRoboKudo())
        extensions.append(PlanRewriting(transformations=transformations))
        return extensions

    @called_positionally
    def build_statechart(self, context: StatechartContext) -> Statechart:
        robot = context.require_extension(extension_type=RobotAccess).robot
        object_type = annotation_class_by_label(self.object_name)
        [searched_object] = context.world.get_semantic_annotations_by_type(
            semantic_annotation_type=object_type
        )
        [arm] = robot.all_arms
        [camera] = context.world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.camera_type
        )
        self.search = SearchRoomAction(
            object_type=object_type,
            room=context.world.get_semantic_annotation_by_name(
                name=self.room_name.replace(" ", "_")
            ),
            detects_only_in_room=True,
            camera=camera,
            obstacle_clearance=self.search_obstacle_clearance,
        )
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    ParkArmsAction(arms=robot.all_arms),
                    self.search,
                    FunctionCall(function=self.print_found_surface),
                    MoveAndPickUpAction.from_graspable_by_closest_grasps(
                        graspable=searched_object,
                        arm=arm,
                        context=context,
                        free_floor_clearance=self.pick_up_free_floor_clearance,
                    ),
                ]
            )
        )
        return statechart

    def print_found_surface(self) -> None:
        """
        Print the name of the surface the last search found the object on.
        """
        print(f"Found the {self.object_name} on: {self.search.found_surface.name.name}")


def main(
    object_name: str = "milk",
    room_name: str = "kitchen",
    headless: bool = False,
    perceives: bool = True,
    camera_type: type[RobotCamera] = HSRBHeadRGBDCamera,
) -> World:
    """
    Run the demonstration.

    :param object_name: The object to search for, as a person names it.
    :param room_name: The room to search, as a person names it.
    :param headless: Whether the physics and RoboKudo run without windows.
    :param perceives: Whether RoboKudo sees, rather than the world model.
    :param camera_type: The camera of the HSR the search looks with and RoboKudo sees
        through.
    :return: The world the object was searched in.
    """
    return SearchDemonstration(
        object_name=object_name,
        room_name=room_name,
        headless=headless,
        camera_type=camera_type,
        simulated_perception=(
            RoboKudoSimulatedPerception(
                camera_type=camera_type,
                analysis_engine=AnalysisEngineProcess(
                    analysis_engine=AnalysisEngineModule.OBJECT_DETECTION,
                    shows_views=not headless,
                    startup_timeout=timedelta(minutes=10),
                ),
            )
            if perceives
            else None
        ),
    ).run()


if __name__ == "__main__":
    main()
