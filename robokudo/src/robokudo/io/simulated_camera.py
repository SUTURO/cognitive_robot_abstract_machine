"""
A camera driver for a simulated robot: what a camera sees in MuJoCo, published the way the
RGB-D camera driver of the real robot publishes it, and RoboKudo perceiving through it.
"""

from __future__ import annotations

# %% Imports

import struct
from dataclasses import dataclass, field
from enum import StrEnum
from typing_extensions import TYPE_CHECKING

import cv2
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster

from robokudo.analysis_engine_process import (
    AnalysisEngineModule,
    AnalysisEngineProcess,
)
from robokudo.descriptors.camera_configs.config_hsr_ros2 import HsrRos2CameraConfig
from robokudo.io.camera_model_adapters import RosCameraModelAdapter
from robokudo.io.exceptions import CameraAnnotationAmbiguous, CameraTypeNotInWorld
from semantic_digital_twin.adapters.multi_sim import MujocoCamera, SimulatedPerception
from semantic_digital_twin.datastructures.camera_model import PinholeCameraModel
from semantic_digital_twin.robots.hsrb import HSRBHeadRGBDCamera
from semantic_digital_twin.spatial_computations.raytracer import RayTracer
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)

if TYPE_CHECKING:
    from rclpy.node import Node
    from rclpy.publisher import Publisher
    from robokudo.descriptors.camera_configs.components import (
        RGBDComponent,
        TfComponent,
    )
    from semantic_digital_twin.adapters.multi_sim import MujocoSim
    from semantic_digital_twin.datastructures.camera_model import FieldOfViewCameraModel
    from semantic_digital_twin.robots.robot_parts import Camera
    from semantic_digital_twin.world import World

# %% Messages of one frame


class CompressedImageFormat(StrEnum):
    """
    The formats of the compressed images an RGB-D camera driver publishes.
    """

    COLOR = "bgr8; jpeg compressed bgr8"
    """
    A JPEG color image.
    """

    DEPTH = "16UC1; compressedDepth"
    """
    A PNG of depths in millimeters with 16 bits per pixel, after a configuration header.
    """


@dataclass(kw_only=True)
class CameraMessages:
    """
    Messages for one camera frame, all with the same timestamp.
    """

    color_image: CompressedImage
    """
    The color image.
    """

    depth_image: CompressedImage
    """
    The depth image, aligned with the color image.
    """

    camera_info: CameraInfo
    """
    The calibration both images were taken with.
    """

    camera_transform: TransformStamped
    """
    The pose of the camera's optical frame in the world frame.
    """


# %% Publishing


@dataclass(kw_only=True)
class SimulatedCameraPublisher:
    """
    Publish simulated camera frames on the configured RoboKudo topics and TF frames.

    The simulated world root is the world frame.
    """

    camera: Camera[FieldOfViewCameraModel]
    """
    The camera whose images to publish.
    """

    simulation: MujocoSim
    """
    The running simulation the camera is mounted in.
    """

    node: Node
    """
    The node to publish through.
    """

    topics: RGBDComponent
    """
    The configuration naming the topics of the images and of the calibration.
    """

    frames: TfComponent
    """
    The configuration naming the camera's optical frame and the world frame.
    """

    maximum_range: float = 10.0
    """
    The farthest depth in meters the camera measures. Farther depths read as missing.
    """

    _color_publisher: Publisher[CompressedImage] = field(init=False)
    """
    Publishes the color images.
    """

    _depth_publisher: Publisher[CompressedImage] = field(init=False)
    """
    Publishes the depth images.
    """

    _camera_info_publisher: Publisher[CameraInfo] = field(init=False)
    """
    Publishes the calibration.
    """

    _transform_broadcaster: TransformBroadcaster = field(init=False)
    """
    Publishes the pose of the camera.
    """

    def __post_init__(self) -> None:
        """Create the ROS publishers for camera frames."""
        self._color_publisher = self.node.create_publisher(
            CompressedImage, self.topics.topic_color, 1
        )
        self._depth_publisher = self.node.create_publisher(
            CompressedImage, self.topics.topic_depth, 1
        )
        self._camera_info_publisher = self.node.create_publisher(
            CameraInfo, self.topics.topic_camera_info, 1
        )
        self._transform_broadcaster = TransformBroadcaster(self.node)

    def capture(self) -> CameraMessages:
        """
        :return: What the camera sees now, as the messages its driver publishes.
        """
        simulator = self.simulation.simulator
        resolution = self.camera.resolution
        camera_name = self.camera.root.name.name
        frame = simulator.capture_rgbd(
            camera_name=camera_name, height=resolution.height, width=resolution.width
        ).result
        color = frame.color
        depth = frame.depth
        depth[depth > self.maximum_range] = -1.0

        header = Header(
            stamp=self.node.get_clock().now().to_msg(), frame_id=self.frames.tf_from
        )
        color_image = CompressedImage(
            header=header,
            format=CompressedImageFormat.COLOR,
            data=cv2.imencode(".jpg", cv2.cvtColor(color, cv2.COLOR_RGB2BGR))[
                1
            ].tobytes(),
        )
        depth_image = CompressedImage(
            header=header,
            format=CompressedImageFormat.DEPTH,
            data=bytes(struct.calcsize("iff"))
            + cv2.imencode(".png", RayTracer.convert_depth_to_millimeters(depth_in_meters=depth))[
                1
            ].tobytes(),
        )
        camera_info = RosCameraModelAdapter.to_camera_info(
            camera_model=PinholeCameraModel.from_field_of_view(
                resolution=resolution, field_of_view=self.camera.field_of_view
            ),
            frame_id=self.frames.tf_from,
        )
        camera_info.header = header
        camera_transform = TransformStamped()
        camera_transform.header = Header(stamp=header.stamp, frame_id=self.frames.tf_to)
        camera_transform.child_frame_id = self.frames.tf_from
        camera_transform.transform.translation.x = float(frame.camera_position[0])
        camera_transform.transform.translation.y = float(frame.camera_position[1])
        camera_transform.transform.translation.z = float(frame.camera_position[2])
        camera_transform.transform.rotation.w = float(frame.camera_quaternion[0])
        camera_transform.transform.rotation.x = float(frame.camera_quaternion[1])
        camera_transform.transform.rotation.y = float(frame.camera_quaternion[2])
        camera_transform.transform.rotation.z = float(frame.camera_quaternion[3])
        return CameraMessages(
            color_image=color_image,
            depth_image=depth_image,
            camera_info=camera_info,
            camera_transform=camera_transform,
        )

    def publish(self) -> None:
        """
        Publish what the camera sees now.
        """
        messages = self.capture()
        self._transform_broadcaster.sendTransform(messages.camera_transform)
        self._color_publisher.publish(messages.color_image)
        self._depth_publisher.publish(messages.depth_image)
        self._camera_info_publisher.publish(messages.camera_info)


# %% Perceiving through a simulated camera


@dataclass(kw_only=True)
class RoboKudoSimulatedPerception(SimulatedPerception):
    """
    An analysis engine perceiving through a camera of the simulated robot, which is
    published the way the camera driver of the real robot publishes it. Left at its
    defaults, it publishes the head camera of the HSR like the real HSR and detects humans.
    The world it perceives gets the frame its answers are given in, at the root.
    """

    camera_type: type[Camera[FieldOfViewCameraModel]] = HSRBHeadRGBDCamera
    """
    The kind of camera the analysis engine sees through, of which the world holds exactly
    one.
    """

    camera_topics: RGBDComponent = field(default_factory=HsrRos2CameraConfig)
    """
    The configuration naming the topics of the images and of the calibration.
    """

    camera_frames: TfComponent = field(default_factory=HsrRos2CameraConfig)
    """
    The configuration naming the camera's optical frame and the world frame.
    """

    analysis_engine: AnalysisEngineProcess = field(
        default_factory=lambda: AnalysisEngineProcess(
            analysis_engine=AnalysisEngineModule.HUMAN_DETECTION
        )
    )
    """
    The analysis engine answering the queries of the plan.
    """

    camera_publisher: SimulatedCameraPublisher | None = field(init=False, default=None)
    """
    Publishes what the camera sees, None before :meth:`start_perceiving`.
    """

    def mount_cameras(self, *, world: World) -> None:
        MujocoCamera.mount(camera=self._find_camera(world=world))
        answer_frame = self.camera_frames.tf_to
        if not world.is_kinematic_structure_entity_in_world_by_name(name=answer_frame):
            BodySpecification(name=answer_frame).spawn(world=world)

    def start_perceiving(self, *, simulation: MujocoSim, ros_node: Node) -> None:
        camera = self._find_camera(world=simulation.world)
        # The running simulation renders the camera by its name, while the MuJoCo camera
        # on its body would keep the world from being copied.
        for mujoco_camera in [
            simulator_property
            for simulator_property in camera.root.simulator_additional_properties
            if isinstance(simulator_property, MujocoCamera)
        ]:
            camera.root.simulator_additional_properties.remove(mujoco_camera)
        self.camera_publisher = SimulatedCameraPublisher(
            camera=camera,
            simulation=simulation,
            node=ros_node,
            topics=self.camera_topics,
            frames=self.camera_frames,
        )
        self.analysis_engine.start()

    def capture_frame(self) -> None:
        self.camera_publisher.publish()

    def stop_perceiving(self) -> None:
        if self.camera_publisher is None:
            return
        self.analysis_engine.stop()

    def _find_camera(self, *, world: World) -> Camera[FieldOfViewCameraModel]:
        """
        :param world: The world holding the robot.
        :return: The camera of :attr:`camera_type` in ``world``.
        :raises CameraTypeNotInWorld: If ``world`` holds no camera of the type.
        :raises CameraAnnotationAmbiguous: If ``world`` holds several.
        """
        cameras = world.get_semantic_annotations_by_type(semantic_annotation_type=self.camera_type)
        if not cameras:
            raise CameraTypeNotInWorld(camera_type=self.camera_type)
        if len(cameras) > 1:
            raise CameraAnnotationAmbiguous(
                camera_names=tuple(str(camera.name) for camera in cameras)
            )
        return cameras[0]
