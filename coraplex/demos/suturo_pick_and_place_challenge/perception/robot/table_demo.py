"""
The real HSR looks at the table before it, says what stands on it from left to right,
such as *I see an apple on the left.*, and logs where each object stands in the world.
Start Giskard, then RoboKudo and the demo from this folder, with ROS 2 sourced::

    python -m robokudo.scripts.main _ae shelf_objects _ros_pkg perception_m1_robokudo
    python table_demo.py
"""

from __future__ import annotations

from abc import abstractmethod
from dataclasses import dataclass, field
from enum import StrEnum
from importlib.util import find_spec
from time import sleep

import numpy as np
from coraplex.demonstrations import RobotDemonstration
from coraplex.perception import RoboKudoQuerying
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import PlanExecutor, RealRobotPlanExecutor
from coraplex.robot_plans.actions.core.robot_body import ParkArmsAction
from cramph.context import ContextExtension, StatechartContext
from cramph.statechart import Statechart
from krrood.patterns.called_positionally import called_positionally
from krrood_spatial_math.spatial_types import Pose
from rclpy.action import ActionClient
from robokudo.annotators.detected_objects_announcer import RobotVoiceInput
from robokudo.annotators.exceptions import RobotVoiceMessagesUnavailable
from robokudo_msgs.msg import ObjectDesignator
from rosidl_runtime_py.utilities import get_action, get_message
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.predefined_maps.kitchen_environment import (
    KitchenEnvironment,
)
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.semantic_annotations.semantic_annotations import Sofa
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world import World

from perception_m1_robokudo.textured_objects import TexturedObject
from shelf_ontology import DetectedObjectCategory
from surfaces import HorizontalRegion, LocatedObject, SurfaceView

# %% an object RoboKudo posed


@dataclass(kw_only=True)
class SeenObjectPose:
    """
    An object RoboKudo answered with, and where it stands relative to the robot's base.
    """

    class_name: str
    """
    The class the YOLO model detects the object as.
    """

    robot_T_object: Pose
    """
    The pose of the object in the frame of the robot's base.
    """


# %% the robot's voice


class RobotVoiceAction(StrEnum):
    """
    The action of the HSR's speech engine that says a sentence and finishes once the
    sentence is said.
    """

    SERVER = "/talk_request_action"
    """
    The name the speech engine serves the action under.
    """

    INTERFACE = "tmc_voice_msgs/action/TalkRequest"
    """
    The action's interface, provided by the robot's ROS workspace.
    """


# %% looking at surfaces and saying what stands on them


@dataclass(kw_only=True)
class SayWhatIsSeenDemonstration(RobotDemonstration):
    """
    The HSR parks its arm, looks at each surface of :attr:`surfaces` from the top down,
    asks RoboKudo what it sees there, logs where each object stands, updates the textured
    ones in the world and says :meth:`describe_surface`, then :meth:`summarize_surfaces`.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The robot of these demos: Toyota's HSR.
    """

    executor_type: type[PlanExecutor] = RealRobotPlanExecutor
    """
    The executor driving the real HSR, whose head camera RoboKudo sees through.
    """

    surfaces: list[SurfaceView] = field(default_factory=list)
    """
    The surfaces the robot looks at.
    """

    look_target_distance: float = 1.0
    """
    How far in front of the robot's base the spot it looks at lies, in meters.
    """

    look_height_above_surface: float = 0.1
    """
    How high above a surface the robot looks, where the objects on it are, in meters.
    """

    surface_width: float = 0.8
    """
    How wide the surfaces are, in meters, split into thirds to say where an object
    stands; the robot stands centered before them.
    """

    surface_contact_tolerance: float = 0.03
    """
    How far below a surface the origin of an object may lie and still count as standing
    on it, in meters, for meshes whose origin lies at their bottom.
    """

    voice_connection_timeout: float = 2.0
    """
    How long the robot waits for its speech engine to listen before it leaves a sentence
    unsaid, in seconds.
    """

    camera_settling_time: float = 0.0
    """
    How long the robot waits after looking at a surface before it asks RoboKudo what
    stands there, in seconds, so that its head camera has come to rest.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(semantic_annotation_type=self.used_robot)

    @called_positionally
    def is_scene_populated(self, world: World) -> bool:
        return bool(world.get_semantic_annotations_by_type(Sofa))

    @called_positionally
    def build_context_extensions(self, world: World) -> list[ContextExtension]:
        return [
            RobotAccess(
                robot=world.get_semantic_annotations_by_type(self.used_robot)[0]
            )
        ]

    @called_positionally
    def build_statechart(self, context: StatechartContext) -> Statechart:
        """
        :return: The statechart parking the robot's arm before it looks around.
        """
        hsrb = context.require_extension(extension_type=RobotAccess).robot
        statechart = Statechart(context=context)
        statechart.add_node(node=ParkArmsAction(arms=hsrb.all_arms))
        return statechart

    def build_surface_look_statechart(
        self, *, context: StatechartContext, surface: SurfaceView
    ) -> Statechart:
        """
        :param context: The context the statechart runs in.
        :param surface: The surface the robot looks at.
        :return: The statechart moving the torso to the state of ``surface`` and looking
            at it, :attr:`look_target_distance` in front of the robot.
        """
        hsrb = context.require_extension(extension_type=RobotAccess).robot
        statechart = Statechart(context=context)
        statechart.add_node(
            node=surface.create_look_action(
                look_target=Pose.from_xyz_rpy(
                    x=self.look_target_distance,
                    z=surface.height + self.look_height_above_surface,
                    reference_frame=hsrb.root,
                )
            )
        )
        return statechart

    @called_positionally
    def perform_plan(self, world: World) -> None:
        """
        Does what :meth:`RobotDemonstration.perform_plan` does, then looks at each
        surface of :attr:`surfaces` from the top down, waits
        :attr:`camera_settling_time` and says :meth:`describe_surface` for it, then
        :meth:`summarize_surfaces`.
        """
        super().perform_plan(world)
        querying = RoboKudoQuerying(ros_node=self.ros_node)
        objects_per_surface = []
        for surface_number, surface in enumerate(
            sorted(self.surfaces, key=lambda viewed: viewed.height, reverse=True),
            start=1,
        ):
            self.execute_statechart(
                world,
                lambda context, viewed=surface: self.build_surface_look_statechart(
                    context=context, surface=viewed
                ),
            )
            sleep(self.camera_settling_time)
            seen_object_poses = self.pose_seen_objects(
                world=world, seen_objects=querying.ask(ObjectDesignator())
            )
            self.ros_node.get_logger().info(
                self.describe_world_positions(
                    world=world, seen_object_poses=seen_object_poses
                )
            )
            self.remove_unseen_textured_objects(
                world=world, seen_object_poses=seen_object_poses, viewed_surface=surface
            )
            self.place_textured_objects_in_world(
                world=world, seen_object_poses=seen_object_poses
            )
            objects = self.locate_surface_objects(
                seen_object_poses=seen_object_poses, surface_height=surface.height
            )
            self.say(
                sentence=self.describe_surface(
                    surface_number=surface_number, objects=objects
                )
            )
            objects_per_surface.append(objects)
        summary = self.summarize_surfaces(objects_per_surface=objects_per_surface)
        if summary is not None:
            self.say(sentence=summary)

    @abstractmethod
    def describe_surface(
        self, *, surface_number: int, objects: list[LocatedObject]
    ) -> str:
        """
        :param surface_number: Which surface it is, counted from 1 at the top.
        :param objects: The objects on the surface, from left to right.
        :return: The sentence the robot says about the surface.
        """

    @abstractmethod
    def summarize_surfaces(
        self, *, objects_per_surface: list[list[LocatedObject]]
    ) -> str | None:
        """
        :param objects_per_surface: The objects on each surface, from the top down, each
            from left to right.
        :return: The sentence the robot says once it has looked at every surface;
            ``None`` if it says nothing more.
        """

    def pose_seen_objects(
        self, *, world: World, seen_objects: list[ObjectDesignator]
    ) -> list[SeenObjectPose]:
        """
        :param world: The world the robot is in.
        :param seen_objects: What RoboKudo answered with.
        :return: The objects of ``seen_objects`` with their pose in the frame of the
            robot's base; objects without a pose are left out.
        """
        [hsrb] = world.get_semantic_annotations_by_type(self.used_robot)
        return [
            SeenObjectPose(
                class_name=seen_object.type,
                robot_T_object=world.transform(
                    RoboKudoQuerying.pose_in(world, seen_object.pose[0]), hsrb.root
                ),
            )
            for seen_object in seen_objects
            if seen_object.pose
        ]

    def place_textured_objects_in_world(
        self, *, world: World, seen_object_poses: list[SeenObjectPose]
    ) -> None:
        """
        Puts each textured object of ``seen_object_poses`` into ``world`` with its mesh
        and its category, standing as :meth:`compute_standing_pose` puts it; one
        already in ``world`` is moved there instead, unless the robot holds it.

        :param world: The world the robot is in.
        :param seen_object_poses: The objects RoboKudo posed; those that are not
            textured, whose size is unknown, are left out.
        """
        for seen_object_pose in seen_object_poses:
            if seen_object_pose.class_name not in TexturedObject:
                continue
            textured_object = TexturedObject(seen_object_pose.class_name)
            world_T_object = world.transform(
                self.compute_standing_pose(
                    seen_object_pose=seen_object_pose, textured_object=textured_object
                ),
                world.root,
            ).homogeneous_matrix
            if not world.is_kinematic_structure_entity_in_world_by_name(
                textured_object.value
            ):
                with world.modify_world():
                    DetectedObjectCategory.categorize_in_semantic_digital_twin(
                        class_name=textured_object.value
                    ).get_annotation_specification(
                        name=textured_object.value,
                        root_specification=BodySpecification.mesh(
                            textured_object.value, str(textured_object.mesh_file)
                        ),
                        parent_connection_specification=Connection6DoFSpecification(),
                    ).spawn(world)
            body = world.get_kinematic_structure_entity_by_name(textured_object.value)
            if body.parent_connection.parent is not world.root:
                continue
            body.parent_connection.origin = world_T_object

    def compute_standing_pose(
        self, *, seen_object_pose: SeenObjectPose, textured_object: TexturedObject
    ) -> Pose:
        """
        :param seen_object_pose: A textured object RoboKudo posed.
        :param textured_object: The textured object it was posed as.
        :return: The pose of the object standing upright, turned only about the vertical,
            with the bottom of its mesh on the surface of :attr:`surfaces` it stands on;
            above no surface, at the height RoboKudo answered with.
        """
        robot_T_object = seen_object_pose.robot_T_object
        robot_V_object_x = robot_T_object.rotation_matrix.x_vector().to_np()
        surface_height = self.supporting_surface_height(height=float(robot_T_object.z))
        height = (
            float(robot_T_object.z)
            if surface_height is None
            else surface_height
            - textured_object.class_mesh.shape.local_frame_bounding_box.min_z
        )
        return Pose.from_xyz_rpy(
            x=robot_T_object.x,
            y=robot_T_object.y,
            z=height,
            yaw=np.arctan2(robot_V_object_x[1], robot_V_object_x[0]),
            reference_frame=robot_T_object.reference_frame,
        )

    def remove_unseen_textured_objects(
        self,
        *,
        world: World,
        seen_object_poses: list[SeenObjectPose],
        viewed_surface: SurfaceView,
    ) -> None:
        """
        Removes from ``world`` each textured object standing on ``viewed_surface`` that
        ``seen_object_poses`` does not hold; one the robot holds stays.

        :param world: The world the robot is in.
        :param seen_object_poses: The objects RoboKudo posed when the robot looked at
            ``viewed_surface``.
        :param viewed_surface: The surface the robot looked at.
        """
        [hsrb] = world.get_semantic_annotations_by_type(self.used_robot)
        seen_class_names = {
            seen_object_pose.class_name for seen_object_pose in seen_object_poses
        }
        unseen_annotations = [
            annotation
            for annotation in world.semantic_annotations
            if annotation.name.name in TexturedObject
            and annotation.name.name not in seen_class_names
            and annotation.root.parent_connection.parent is world.root
            and self.supporting_surface_height(
                height=float(world.transform(annotation.root.global_pose, hsrb.root).z)
            )
            == viewed_surface.height
        ]
        with world.modify_world():
            for annotation in unseen_annotations:
                world.remove_semantic_annotation(annotation)
                world.remove_connection(annotation.root.parent_connection)
                world.remove_kinematic_structure_entity(annotation.root)

    @staticmethod
    def describe_world_positions(
        *, world: World, seen_object_poses: list[SeenObjectPose]
    ) -> str:
        """
        :param world: The world the robot is in.
        :param seen_object_poses: The objects RoboKudo posed.
        :return: The log line naming each object with its position in the world's root
            frame, in meters.
        """
        positions = []
        for seen_object_pose in seen_object_poses:
            world_T_object = world.transform(
                seen_object_pose.robot_T_object, world.root
            )
            position = world_T_object.position.to_np()[:3].round(3).tolist()
            positions.append(f"{seen_object_pose.class_name} at {position}")
        return f"RoboKudo poses: {positions}"

    def locate_surface_objects(
        self, *, seen_object_poses: list[SeenObjectPose], surface_height: float
    ) -> list[LocatedObject]:
        """
        :param seen_object_poses: The objects RoboKudo posed.
        :param surface_height: How high above the floor the surface lies.
        :return: The objects of ``seen_object_poses`` that stand on the surface at
            ``surface_height``, from left to right, each with the third of
            :attr:`surface_width` it stands in.
        """
        poses_on_surface_from_left = sorted(
            (
                seen_object_pose
                for seen_object_pose in seen_object_poses
                if self.supporting_surface_height(
                    height=float(seen_object_pose.robot_T_object.z)
                )
                == surface_height
            ),
            key=lambda seen_object_pose: float(seen_object_pose.robot_T_object.y),
            reverse=True,
        )
        return [
            LocatedObject(
                class_name=seen_object_pose.class_name,
                region=HorizontalRegion.from_leftward_offset(
                    leftward_offset=float(seen_object_pose.robot_T_object.y),
                    width=self.surface_width,
                ),
            )
            for seen_object_pose in poses_on_surface_from_left
        ]

    def supporting_surface_height(self, *, height: float) -> float | None:
        """
        :param height: How high above the floor an object's origin is, in meters.
        :return: How high the surface of :attr:`surfaces` the object stands on lies,
            within :attr:`surface_contact_tolerance`; ``None`` below the lowest.
        """
        return max(
            (
                surface.height
                for surface in self.surfaces
                if surface.height - self.surface_contact_tolerance <= height
            ),
            default=None,
        )

    def say(self, *, sentence: str) -> None:
        """
        Logs ``sentence`` and has the robot say it in English, returning once it is
        said; leaves it unsaid if no speech engine serves
        :attr:`RobotVoiceAction.SERVER` within :attr:`voice_connection_timeout`.

        :param sentence: What the robot says.
        :raises RobotVoiceMessagesUnavailable: If the robot's ROS workspace is not
            sourced.
        """
        self.ros_node.get_logger().info(sentence)
        if find_spec(RobotVoiceInput.MESSAGE.split("/")[0]) is None:
            raise RobotVoiceMessagesUnavailable(message_type=RobotVoiceInput.MESSAGE)
        talk_request_type = get_action(RobotVoiceAction.INTERFACE)
        talk_request_client = ActionClient(
            self.ros_node, talk_request_type, RobotVoiceAction.SERVER
        )
        if not talk_request_client.wait_for_server(
            timeout_sec=self.voice_connection_timeout
        ):
            self.ros_node.get_logger().warning(
                f"No speech engine serves {RobotVoiceAction.SERVER}; left unsaid."
            )
            talk_request_client.destroy()
            return
        voice_message_type = get_message(RobotVoiceInput.MESSAGE)
        talk_request_client.send_goal(
            talk_request_type.Goal(
                data=voice_message_type(
                    language=voice_message_type.ENGLISH, sentence=sentence
                )
            )
        )
        talk_request_client.destroy()


# %% the table


@dataclass(kw_only=True)
class TableDemonstration(SayWhatIsSeenDemonstration):
    """
    The HSR looks at the table in front of it and says what stands on it from left to
    right.
    """

    ros_node_name: str = "hsr_table_demo"
    """
    Name of the ROS node the demo registers.
    """

    surfaces: list[SurfaceView] = field(
        default_factory=lambda: [SurfaceView(height=0.7, torso_state=TorsoState.LOW)]
    )
    """
    The top of the table, the only surface the robot looks at.
    """

    def describe_surface(
        self, *, surface_number: int, objects: list[LocatedObject]
    ) -> str:
        if not objects:
            return "I do not see any objects."
        return f"I see {LocatedObject.join_descriptions(located_objects=objects)}."

    def summarize_surfaces(
        self, *, objects_per_surface: list[list[LocatedObject]]
    ) -> str | None:
        return None


# %% running it


def main(
    executor_type: type[PlanExecutor] = TableDemonstration.executor_type,
) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :return: The world the robot looked around in.
    """
    return TableDemonstration(executor_type=executor_type).run()


if __name__ == "__main__":
    main()
