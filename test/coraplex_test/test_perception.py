"""
Coverage for the perception sources and for writing their detections into the world.

The sim and the real robot run the same plan; only the source of the detections differs.
These tests pin that seam: that the right source is chosen for an execution type, that
each source reports the same :class:`~coraplex.perception.Detection` shape, and that
applying a detection moves the annotated body.
"""

from __future__ import annotations

import inspect
import json
import threading
import time
from copy import deepcopy
from dataclasses import dataclass, field
from datetime import timedelta
from enum import StrEnum
from unittest.mock import Mock

import numpy as np
import pytest
import rclpy
import coraplex.perception as perception_module
from coraplex.robot_plans.actions.core.exceptions import DetectionTargetMissing
from rclpy.action import ActionServer
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rosidl_runtime_py.utilities import get_action

from coraplex.datastructures.enums import (
    DetectionTechnique,
    PerceptionSource,
)
from coraplex.exceptions import (
    AmbiguousDetection,
    MotionDidNotFinish,
    PerceivedObjectNotInWorld,
    PerceptionSourceUnavailable,
    UnidentifiedDetections,
)
from coraplex.perception import PerceptionTask, SeatPerceptionTask, SeatQueryTerm
from coraplex.perception import (
    ROBOKUDO_QUERY_ACTION_NAME,
    Detection,
    DoingLaundryInterface,
    LaundryBasketPerception,
    LaundryGraspPerception,
    PerceptionInterface,
    PerceptionQuery,
    CameraFrameCapture,
    RoboKudoPerception,
    RoboKudoQuery,
    RoboKudoQueryTask,
    WorldPerception,
)
from coraplex.robot_plans.actions.core.misc import DetectAction, DetectSeatsAction
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from cramph.composites import TryInOrder
from cramph.context import StatechartContext
from cramph.data_types import LifeCycleValue, ObservationStateValue
from cramph.exceptions import NodesMissingContextExtensionsError
from cramph.node import StatechartNode
from cramph.statechart import Statechart
from giskardpy.motion_control import MotionControl
from giskardpy.motion_statechart.graph_node import EndMotion, MotionStatechartNode
from giskardpy.motion_statechart.ros_context import RosContextExtension
from giskardpy.motion_statechart.tasks.cartesian_tasks import (
    CartesianPose,
    CartesianPosition,
)
from krrood.adapters.json_serializer import from_json, to_json
from krrood.patterns.called_positionally import called_positionally
from semantic_digital_twin.adapters.world_entity_kwargs_tracker import (
    WorldEntityWithIDKwargsTracker,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.robots.hsrb import HSRB, HSRBHeadRGBDCamera
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Bowl,
    Chair,
    Cloth,
    Floor,
    Human,
    LaundryBasket,
    Milk,
    Room,
)
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix, Point3
from krrood_spatial_math.spatial_types import Pose
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
    RegionSpecification,
)
from semantic_digital_twin.world import World
from typing_extensions import Any
from semantic_digital_twin.world_description.geometry import (
    Scale,
    VolumetricBoundingBox,
)
from semantic_digital_twin.world_description.kinematic_chain import KinematicChain
from semantic_digital_twin.world_description.world_entity import Region
from .conftest import motion_nodes_in_physics_of, motion_nodes_of
from ..plan_running import robot_executor, statechart_of
from ..plan_running import run_plan
from ..semantic_digital_twin_test.test_predefined_maps.test_kitchen_sofa_seats import (
    replayed,
)

PERCEIVED_MILK_POSITION = (2.6, 2.2, 1.05)
"""
Where the perception sources in these tests claim to have seen the milk.

Offset from where the fixture spawns it (2.37, 2.0, 1.05) so that a body which did not
move fails the assertions.
"""

# %% a body described by more than one annotation


@dataclass(eq=False)
class SpecializedMilk(Milk):
    """
    A milk annotation narrower than :class:`Milk` itself.

    A query for the base type answers with both, which is how one body comes to carry
    several annotations of the queried type.
    """


# %% choosing a source


@pytest.mark.parametrize(
    "source_kind, expected_source",
    [
        (PerceptionSource.WORLD_MODEL, WorldPerception),
        (PerceptionSource.ROBOKUDO, RoboKudoPerception),
    ],
)
def test_each_kind_of_perception_source_answers_through_its_own_interface(
    source_kind, expected_source
) -> None:
    """
    The plan does not change between sim and real; the kind of source alone decides
    where detections come from.
    """
    source = PerceptionInterface.for_source(source_kind, ros_node=None)

    assert type(source) is expected_source


# %% applying detections


def test_detection_moves_the_annotated_body_to_the_perceived_pose(
    pr2_apartment_context,
):
    """
    Applying a detection is what makes perception load-bearing: the body ends up where
    the source saw it, not where it was spawned.
    """
    world, view, extensions = pr2_apartment_context
    milk_body = world.get_body_by_name("milk.stl")
    perceived_pose = Pose.from_xyz_rpy(
        *PERCEIVED_MILK_POSITION, reference_frame=world.root
    )

    annotations = Detection(semantic_annotation=Milk, pose=perceived_pose).apply_to(
        world
    )

    assert annotations == world.get_semantic_annotations_by_type(Milk)
    np.testing.assert_allclose(
        milk_body.global_pose.position.to_np().flatten()[:3],
        PERCEIVED_MILK_POSITION,
        atol=1e-9,
    )


def test_detection_of_an_object_the_world_does_not_hold_is_rejected(
    pr2_apartment_context,
):
    """
    An annotation with nothing behind it in the world has no body to write a pose to, so
    it must not pass silently.
    """
    world, view, extensions = pr2_apartment_context

    with pytest.raises(PerceivedObjectNotInWorld):
        Detection(
            semantic_annotation=Bowl,
            pose=Pose(reference_frame=world.root),
        ).apply_to(world)


def test_detection_matching_several_bodies_is_rejected(pr2_apartment_context):
    """
    With the annotation on two different bodies there is no way to tell which one was
    seen, so the ambiguity is reported instead of guessed away.
    """
    world, view, extensions = pr2_apartment_context
    with world.modify_world():
        world.add_semantic_annotation(Milk(root=world.get_body_by_name("spoon.stl")))

    with pytest.raises(AmbiguousDetection):
        Detection(
            semantic_annotation=Milk, pose=Pose(reference_frame=world.root)
        ).apply_to(world)


def test_several_annotations_on_one_body_are_not_ambiguous(pr2_apartment_context):
    """
    Two annotations describing the same body name one object, so the detection applies
    to both rather than being rejected.
    """
    world, view, extensions = pr2_apartment_context
    milk_body = world.get_body_by_name("milk.stl")
    with world.modify_world():
        world.add_semantic_annotation(Milk(root=milk_body))
    perceived_pose = Pose.from_xyz_rpy(
        *PERCEIVED_MILK_POSITION, reference_frame=world.root
    )

    annotations = Detection(semantic_annotation=Milk, pose=perceived_pose).apply_to(
        world
    )

    assert len(annotations) == 2
    assert {annotation.root for annotation in annotations} == {milk_body}
    np.testing.assert_allclose(
        milk_body.global_pose.position.to_np().flatten()[:3],
        PERCEIVED_MILK_POSITION,
        atol=1e-9,
    )


def test_an_upside_down_detection_is_flipped_without_moving_the_body(
    pr2_apartment_context,
):
    """
    An object reported upside down is turned back z up before it is written.

    That correction is a rotation, so the body still ends up at the reported position.
    """
    world, view, extensions = pr2_apartment_context
    milk_body = world.get_body_by_name("milk.stl")
    upside_down_pose = Pose.from_xyz_rpy(
        *PERCEIVED_MILK_POSITION, roll=np.pi, reference_frame=world.root
    )

    Detection(semantic_annotation=Milk, pose=upside_down_pose).apply_to(world)

    np.testing.assert_allclose(
        milk_body.global_pose.position.to_np().flatten()[:3],
        PERCEIVED_MILK_POSITION,
        atol=1e-9,
    )
    assert milk_body.global_pose.rotation_matrix.z_vector().to_np().flatten()[2] > 0


# %% distrusting a source's orientation


def test_untrusted_orientation_still_moves_the_body_to_the_perceived_position(
    pr2_apartment_context,
):
    """
    With ``trust_orientation=False``, the position still comes from the detection: only
    the orientation is left alone.
    """
    world, view, extensions = pr2_apartment_context
    milk_body = world.get_body_by_name("milk.stl")
    perceived_pose = Pose.from_xyz_rpy(
        *PERCEIVED_MILK_POSITION, yaw=np.pi / 2, reference_frame=world.root
    )

    Detection(semantic_annotation=Milk, pose=perceived_pose).apply_to(
        world, trust_orientation=False
    )

    np.testing.assert_allclose(
        milk_body.global_pose.position.to_np().flatten()[:3],
        PERCEIVED_MILK_POSITION,
        atol=1e-9,
    )


def test_untrusted_orientation_keeps_the_bodys_existing_orientation(
    pr2_apartment_context,
):
    """
    The detected rotation (a 90 degree yaw here) must not reach the body: it keeps
    whatever rotation it already had before the detection was applied.
    """
    world, view, extensions = pr2_apartment_context
    milk_body = world.get_body_by_name("milk.stl")
    orientation_before_detection = (
        milk_body.parent_connection.origin.rotation_matrix.to_np()
    )
    perceived_pose = Pose.from_xyz_rpy(
        *PERCEIVED_MILK_POSITION, yaw=np.pi / 2, reference_frame=world.root
    )

    Detection(semantic_annotation=Milk, pose=perceived_pose).apply_to(
        world, trust_orientation=False
    )

    np.testing.assert_allclose(
        milk_body.parent_connection.origin.rotation_matrix.to_np(),
        orientation_before_detection,
        atol=1e-9,
    )


def test_trusting_orientation_is_the_default():
    """
    Existing callers of ``apply_to`` must keep getting the detected orientation applied
    unless they explicitly opt out.
    """
    assert (
        inspect.signature(Detection.apply_to).parameters["trust_orientation"].default
        is True
    )


# %% reading detections out of the world


def test_world_perception_uses_the_camera_in_the_query(
    hsr_world_copy: World, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    Visibility is checked through the camera selected for the query.
    """
    world = hsr_world_copy
    [robot] = world.get_semantic_annotations_by_type(HSRB)
    [camera] = world.get_semantic_annotations_by_type(HSRBHeadRGBDCamera)
    milk = Milk.get_annotation_specification(
        name="milk",
        root_specification=BodySpecification.box("milk", Scale(0.1, 0.1, 0.1)),
    ).spawn(world)
    region = VolumetricBoundingBox(
        origin=HomogeneousTransformationMatrix(reference_frame=world.root),
        min_x=-1,
        min_y=-1,
        min_z=-1,
        max_x=1,
        max_y=1,
        max_z=1,
    )
    visibility = Mock(return_value=Mock(return_value=True))
    monkeypatch.setattr(perception_module, "VisibleTo", visibility)
    query = PerceptionQuery(Milk, region, robot, world, camera=camera)

    assert query.from_world() == [milk.root]
    assert visibility.call_args.kwargs["camera"] is camera


def test_a_query_restores_its_camera_in_the_receiving_world(
    hsr_world_copy: World,
) -> None:
    """
    A serialized query resolves the camera against the receiving world.
    """
    world = hsr_world_copy
    [robot] = world.get_semantic_annotations_by_type(HSRB)
    [camera] = world.get_semantic_annotations_by_type(HSRBHeadRGBDCamera)
    region = VolumetricBoundingBox(
        origin=HomogeneousTransformationMatrix(reference_frame=world.root),
        min_x=-1,
        min_y=-1,
        min_z=-1,
        max_x=1,
        max_y=1,
        max_z=1,
    )
    receiving_world = deepcopy(world)
    query = PerceptionQuery(Milk, region, robot, world, camera=camera)

    restored = from_json(to_json(query), **receiving_world_kwargs(receiving_world))

    assert restored.camera is receiving_world.get_world_entity_with_id_by_id(camera.id)


# %% rooms


def add_square_room(
    world: World, *, center_x: float, center_y: float, half_width: float = 1.0
) -> Room:
    """
    Add a room whose square floor is centred on a point of the floor plan.

    :param world: The world to add the room to.
    :param center_x: The x coordinate of the middle of the floor.
    :param center_y: The y coordinate of the middle of the floor.
    :param half_width: Half the width of the floor, in meters.
    :return: The room.
    """
    with world.modify_world():
        floor = Floor.create_with_new_body_from_polytope_in_world(
            name="room_floor",
            world=world,
            floor_polytope=[
                Point3(x_side * half_width, y_side * half_width, 0)
                for x_side, y_side in ((-1, -1), (1, -1), (1, 1), (-1, 1))
            ],
            world_root_T_self=HomogeneousTransformationMatrix.from_xyz_rpy(
                x=center_x, y=center_y
            ),
        )
        room = Room(floor=floor, name=PrefixedName("room"))
        world.add_semantic_annotation(room)
    return room


def test_a_query_restores_its_room_in_the_receiving_world(
    pr2_apartment_context, whole_scene_region
) -> None:
    """
    A serialized query resolves the room its objects have to be in against the receiving
    world.
    """
    world, view, extensions = pr2_apartment_context
    room = add_square_room(world, center_x=0, center_y=0)
    receiving_world = deepcopy(world)
    query = PerceptionQuery(Milk, whole_scene_region, view, world, room=room)

    restored = from_json(to_json(query), **receiving_world_kwargs(receiving_world))

    assert restored.room is receiving_world.get_world_entity_with_id_by_id(room.id)


def test_world_perception_reports_the_pose_the_world_holds(
    pr2_apartment_context, whole_scene_region
):
    """
    The simulated source stands in for a perfect sensor, so its detection must match the
    body's current pose rather than any stored or spawned value.
    """
    world, view, extensions = pr2_apartment_context
    milk_body = world.get_body_by_name("milk.stl")
    milk_body.parent_connection.origin = HomogeneousTransformationMatrix.from_xyz_rpy(
        *PERCEIVED_MILK_POSITION, reference_frame=world.root
    )
    query = PerceptionQuery(Milk, whole_scene_region, view, world)

    detection = WorldPerception().detect(query)

    assert detection.semantic_annotation is Milk
    np.testing.assert_allclose(
        detection.pose.position.to_np().flatten()[:3],
        milk_body.global_pose.position.to_np().flatten()[:3],
        atol=1e-9,
    )


def test_a_body_carrying_several_annotations_is_reported_once(
    pr2_apartment_context, whole_scene_region
):
    """
    Two annotations describing the same body name one object, so the world answers with
    that object once rather than with a candidate per annotation.
    """
    world, view, extensions = pr2_apartment_context
    milk_body = world.get_body_by_name("milk.stl")
    with world.modify_world():
        world.add_semantic_annotation(SpecializedMilk(root=milk_body))
    query = PerceptionQuery(Milk, whole_scene_region, view, world)

    assert query.from_world() == [milk_body]

    detection = WorldPerception().detect(query)

    assert detection.semantic_annotation is Milk


def test_world_perception_follows_the_robots_head(
    pr2_apartment_context, whole_scene_region
):
    """
    The simulated source answers from the robot's camera, so turning the head away from
    a body has to take it out of the answer.
    """
    world, view, extensions = pr2_apartment_context
    milk_body = world.get_body_by_name("milk.stl")
    query = PerceptionQuery(Milk, whole_scene_region, view, world)

    assert query.from_world() == [milk_body]

    head_pan = world.get_degree_of_freedom_by_name("head_pan_joint")
    world.state[head_pan.id].position = np.pi
    world.notify_state_change()

    assert query.from_world() == []


def test_world_perception_reports_nothing_outside_the_queried_region(
    pr2_apartment_context, empty_region
):
    """
    The region is part of the question, so a body outside it is not an answer.
    """
    world, view, extensions = pr2_apartment_context
    query = PerceptionQuery(Milk, empty_region, view, world)

    assert WorldPerception().detect(query) is None


@dataclass
class PerceptionReportingCandidates(PerceptionInterface):
    """
    A source that sees the same candidates whatever it is asked.
    """

    candidates: list[Detection]
    """
    What the source reports for every query.
    """

    def look_for(self, query: PerceptionQuery) -> list[Detection]:
        return self.candidates


def test_ambiguity_is_reported_with_the_number_of_candidates(
    pr2_apartment_context, whole_scene_region
):
    """
    What a source refuses to choose between is the candidates it saw, so that is the
    number the failure carries, whatever else the world holds.
    """
    world, view, extensions = pr2_apartment_context
    query = PerceptionQuery(Milk, whole_scene_region, view, world)
    candidates = [
        Detection(semantic_annotation=Milk, pose=world.root.global_pose),
        Detection(semantic_annotation=Milk, pose=world.root.global_pose),
    ]

    with pytest.raises(UnidentifiedDetections) as raised:
        PerceptionReportingCandidates(candidates).detect(
            query, accept_first_if_multiple=False
        )

    assert raised.value.candidate_count == len(candidates)


def test_accepting_the_first_candidate_answers_with_one_detection(
    pr2_apartment_context, whole_scene_region
):
    """
    A caller that has said it may take any of the candidates gets a single detection
    instead of the ambiguity failure.
    """
    world, view, extensions = pr2_apartment_context
    query = PerceptionQuery(Milk, whole_scene_region, view, world)
    first = Detection(semantic_annotation=Milk, pose=world.root.global_pose)
    candidates = [
        first,
        Detection(semantic_annotation=Milk, pose=world.root.global_pose),
    ]

    assert (
        PerceptionReportingCandidates(candidates).detect(
            query, accept_first_if_multiple=True
        )
        is first
    )


# %% perception correcting a grasp


def test_detection_corrects_a_grasp_planned_before_it(pr2_apartment_context):
    """
    What the whole seam is for: the plan is expanded (and the grasp planned) against
    whatever pose the world happened to hold, and the detection that runs afterwards
    moves the grasp with the object.

    Without this, a wrong prior in the world silently aims the reach at empty space.
    """
    world, view, extensions = pr2_apartment_context
    milk = world.get_semantic_annotations_by_type(Milk)[0]
    milk_body = milk.root
    wrong_prior = (1.0, 1.0, 1.0)
    milk_body.parent_connection.origin = HomogeneousTransformationMatrix.from_xyz_rpy(
        *wrong_prior, reference_frame=world.root
    )

    plan = PickUpAction(
        grasp_candidate=milk.grasp_candidates()[0],
        arm=view.right_arm,
    )
    targets = [
        node.goal_pose
        for node in motion_nodes_of(plan, extensions)
        if isinstance(node, CartesianPose)
    ]

    tool_P_grasp = (
        view.right_arm.end_effector.tool_P_grasp_when_closed.to_np().flatten()[:3]
    )

    def distances_to(position) -> list[float]:
        """
        How far each motion puts the point the fingers meet at from a position: that is
        the point a goal is aimed at, not the tool frame.
        """
        distances = []
        for target in targets:
            root_T_tool = world.transform(target, world.root).to_np()
            fingers = root_T_tool[:3, :3] @ tool_P_grasp + root_T_tool[:3, 3]
            distances.append(float(np.linalg.norm(fingers - np.array(position))))
        return distances

    # Planned against the wrong prior, one motion sits exactly on the believed object.
    assert min(distances_to(wrong_prior)) < 1e-9
    assert min(distances_to(PERCEIVED_MILK_POSITION)) > 1.0

    Detection(
        semantic_annotation=Milk,
        pose=Pose.from_xyz_rpy(*PERCEIVED_MILK_POSITION, reference_frame=world.root),
    ).apply_to(world)

    assert min(distances_to(PERCEIVED_MILK_POSITION)) < 1e-9


# %% reading detections off the robokudo action


@dataclass
class ReportedObject:
    """
    One object a stand-in perception pipeline claims to have seen.
    """

    class_label: str
    """
    Label to report it under; empty for a pipeline that localizes without recognizing.
    """

    position: tuple[float, float, float]
    """
    Where to report it.
    """

    uid: str = ""
    """
    The identifier to report it under; empty for an object the pipeline does not know.
    """

    attribute: list[str] = field(default_factory=list)
    """
    The attributes to report it with, such as whether a seat is free.
    """


class RecordedQueryServer:
    """
    Action server answering every perception query with a fixed set of object
    designators.

    Stands in for a running perception pipeline so the conversion from its message
    format into a :class:`~coraplex.perception.Detection` is exercised without one, and
    so the cases a real pipeline produces — nothing found, several candidates, no class
    label — can each be reproduced.
    """

    def __init__(
        self, node_name: str, action_name: str, reports: list[ReportedObject]
    ) -> None:
        from robokudo_msgs.action import Query

        self.reports = reports
        self.received_types = []
        self.received_queries = []
        self.received_designators = []
        self.node = rclpy.create_node(node_name)
        self.server = ActionServer(self.node, Query, action_name, self.execute_callback)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(
            target=self.executor.spin, daemon=True, name=node_name
        )
        self.thread.start()

    def execute_callback(self, goal_handle):
        from geometry_msgs.msg import PoseStamped
        from robokudo_msgs.action import Query
        from robokudo_msgs.msg import ObjectDesignator
        from std_msgs.msg import Header

        self.received_types.append(goal_handle.request.obj.type)
        self.received_queries.append(goal_handle.request.query)
        self.received_designators.append(goal_handle.request.obj)
        goal_handle.succeed()

        designators = []
        for report in self.reports:
            pose_stamped = PoseStamped(header=Header(frame_id="map"))
            (
                pose_stamped.pose.position.x,
                pose_stamped.pose.position.y,
                pose_stamped.pose.position.z,
            ) = report.position
            pose_stamped.pose.orientation.w = 1.0
            designators.append(
                ObjectDesignator(
                    uid=report.uid,
                    type=report.class_label,
                    attribute=report.attribute,
                    pose=[pose_stamped],
                )
            )
        return Query.Result(res=designators)

    def stop(self):
        self.server.destroy()
        self.executor.shutdown()
        self.thread.join(timeout=2.0)
        self.node.destroy_node()


@pytest.fixture
def robokudo_query_server(rclpy_node):
    """
    A stand-in perception pipeline serving the query action on its own node.
    """
    pytest.importorskip("robokudo_msgs")
    server = RecordedQueryServer(
        node_name="robokudo_stand_in",
        action_name="robokudo/query",
        reports=[ReportedObject("Milk", PERCEIVED_MILK_POSITION)],
    )
    yield server
    server.stop()


@pytest.fixture
def query_server_reporting(rclpy_node):
    """
    Start a stand-in pipeline reporting whatever a test asks it to.
    """
    pytest.importorskip("robokudo_msgs")
    started = []

    def start(reports: list[ReportedObject]) -> RecordedQueryServer:
        server = RecordedQueryServer(
            node_name="robokudo_stand_in",
            action_name="robokudo/query",
            reports=reports,
        )
        started.append(server)
        return server

    yield start
    for server in started:
        server.stop()


def test_robokudo_detection_is_named_and_placed_by_the_pipeline(
    pr2_apartment_context, whole_scene_region, rclpy_node, robokudo_query_server
):
    """
    The real source is asked for the queried annotation and contributes the pose;
    everything downstream treats its detection the same as a simulated one.
    """
    world, view, extensions = pr2_apartment_context
    query = PerceptionQuery(Milk, whole_scene_region, view, world)

    detection = RoboKudoPerception(ros_node=rclpy_node).detect(query)

    assert robokudo_query_server.received_types == ["milk"]
    assert detection.semantic_annotation is Milk
    np.testing.assert_allclose(
        detection.pose.position.to_np().flatten()[:3],
        PERCEIVED_MILK_POSITION,
        atol=1e-9,
    )


def test_robokudo_detection_moves_the_body_in_the_world(
    pr2_apartment_context, whole_scene_region, rclpy_node, robokudo_query_server
):
    """
    End to end for the real path: what the pipeline reports is what the world ends up
    holding, which is what the grasp is later planned against.
    """
    world, view, extensions = pr2_apartment_context
    query = PerceptionQuery(Milk, whole_scene_region, view, world)

    RoboKudoPerception(ros_node=rclpy_node).detect(query).apply_to(world)

    np.testing.assert_allclose(
        world.get_body_by_name("milk.stl").global_pose.position.to_np().flatten()[:3],
        PERCEIVED_MILK_POSITION,
        atol=1e-9,
    )


def test_robokudo_detection_outside_the_queried_room_is_not_an_answer(
    pr2_apartment_context, whole_scene_region, rclpy_node, robokudo_query_server
):
    """
    Asked for an object in a room, the milk the pipeline sees in another room is no
    answer, so it is not moved there.
    """
    world, view, extensions = pr2_apartment_context
    room = add_square_room(world, center_x=-5, center_y=-5)
    query = PerceptionQuery(Milk, whole_scene_region, view, world, room=room)

    assert RoboKudoPerception(ros_node=rclpy_node).detect(query) is None


def test_robokudo_detection_in_the_queried_room_is_an_answer(
    pr2_apartment_context, whole_scene_region, rclpy_node, robokudo_query_server
):
    """
    Asked for an object in a room, the milk the pipeline sees in that room is the
    answer.
    """
    world, view, extensions = pr2_apartment_context
    perceived_x, perceived_y, _ = PERCEIVED_MILK_POSITION
    room = add_square_room(world, center_x=perceived_x, center_y=perceived_y)
    query = PerceptionQuery(Milk, whole_scene_region, view, world, room=room)

    detection = RoboKudoPerception(ros_node=rclpy_node).detect(query)

    np.testing.assert_allclose(
        detection.pose.position.to_np().flatten()[:3],
        PERCEIVED_MILK_POSITION,
        atol=1e-9,
    )


# %% pipelines that localize without recognizing


def test_untyped_detection_is_identified_from_the_query(
    pr2_apartment_context, whole_scene_region, rclpy_node, query_server_reporting
):
    """
    A pipeline of plane and cluster annotators reports where an object is but not what
    it is, so the annotation comes from what was asked for.
    """
    world, view, extensions = pr2_apartment_context
    query_server_reporting([ReportedObject("", PERCEIVED_MILK_POSITION)])
    query = PerceptionQuery(Milk, whole_scene_region, view, world)

    detection = RoboKudoPerception(ros_node=rclpy_node).detect(query)

    assert detection.semantic_annotation is Milk
    np.testing.assert_allclose(
        detection.pose.position.to_np().flatten()[:3],
        PERCEIVED_MILK_POSITION,
        atol=1e-9,
    )


def test_pipeline_reporting_nothing_answers_without_a_detection(
    pr2_apartment_context, whole_scene_region, rclpy_node, query_server_reporting
):
    """
    An empty report is answered as "saw nothing", which the detection's task turns into
    a failure.
    """
    world, view, extensions = pr2_apartment_context
    query_server_reporting([])
    query = PerceptionQuery(Milk, whole_scene_region, view, world)

    assert RoboKudoPerception(ros_node=rclpy_node).detect(query) is None


def test_several_untyped_candidates_are_not_guessed_between(
    pr2_apartment_context, whole_scene_region, rclpy_node, query_server_reporting
):
    """
    Without a class label there is nothing to tell two clusters apart, so the ambiguity
    is reported rather than resolved by picking one.
    """
    world, view, extensions = pr2_apartment_context
    query_server_reporting(
        [
            ReportedObject("", PERCEIVED_MILK_POSITION),
            ReportedObject("", (1.0, 1.0, 1.0)),
        ]
    )
    query = PerceptionQuery(Milk, whole_scene_region, view, world)

    with pytest.raises(UnidentifiedDetections):
        RoboKudoPerception(ros_node=rclpy_node).detect(query)


def test_a_caller_that_accepts_any_candidate_gets_one_of_them(
    pr2_apartment_context, whole_scene_region, rclpy_node, query_server_reporting
):
    """
    Ambiguity is only refused for a caller that needs the right object; one that has
    said any of them will do is answered with the first the pipeline reported.
    """
    world, view, extensions = pr2_apartment_context
    query_server_reporting(
        [
            ReportedObject("", PERCEIVED_MILK_POSITION),
            ReportedObject("", (1.0, 1.0, 1.0)),
        ]
    )
    query = PerceptionQuery(Milk, whole_scene_region, view, world)

    detection = RoboKudoPerception(ros_node=rclpy_node).detect(
        query, accept_first_if_multiple=True
    )

    assert detection.semantic_annotation is Milk
    np.testing.assert_allclose(
        detection.pose.position.to_np().flatten()[:3],
        PERCEIVED_MILK_POSITION,
        atol=1e-9,
    )


def test_labelled_candidates_are_narrowed_to_the_requested_type(
    pr2_apartment_context, whole_scene_region, rclpy_node, query_server_reporting
):
    """
    Once a classifying annotator is in the pipeline its labels are used to discard the
    objects that were not asked for, instead of reporting them as ambiguous.
    """
    world, view, extensions = pr2_apartment_context
    query_server_reporting(
        [
            ReportedObject("Milk", PERCEIVED_MILK_POSITION),
            ReportedObject("Spoon", (1.0, 1.0, 1.0)),
        ]
    )
    query = PerceptionQuery(Milk, whole_scene_region, view, world)

    detection = RoboKudoPerception(ros_node=rclpy_node).detect(query)

    assert detection.semantic_annotation is Milk


# %% perception inside the motion chart


def build_perception_task(
    task: StatechartNode, world: World, ros_node: Node
) -> Statechart:
    """
    Put a perception node through the build phase a motion state chart would give it.

    :param task: The task to build.
    :param world: The world the chart runs against.
    :param ros_node: Node the task reaches a real perception pipeline through.
    :return: The statechart holding the task, in the context it was built with.
    """
    context = StatechartContext(world=world)
    MotionControl().extend_context(context=context)
    context.add_extension(extension=RosContextExtension(ros_node=ros_node))
    statechart = Statechart(context=context)
    statechart.add_node(node=task)
    task.build()
    return statechart


def run_perception_task(task: StatechartNode) -> None:
    """
    Start a built perception task and tick it once, as its chart does.

    :param task: The built task to run.
    """
    task.on_start()
    assert task.on_tick() == ObservationStateValue.TRUE


def test_perception_task_is_a_plain_statechart_node(
    pr2_apartment_context, whole_scene_region
) -> None:
    """
    Answering a query moves nothing, so the node adds no motion constraints and needs no
    motion control to be built.
    """
    world, view, extensions = pr2_apartment_context
    query = PerceptionQuery(Milk, whole_scene_region, view, world)

    task = PerceptionTask(query=query, answered_by=PerceptionSource.WORLD_MODEL)

    assert not isinstance(task, MotionStatechartNode)


def test_perception_task_needs_ros_access(
    pr2_apartment_context, whole_scene_region
) -> None:
    world, view, extensions = pr2_apartment_context
    query = PerceptionQuery(Milk, whole_scene_region, view, world)
    statechart = Statechart(context=StatechartContext(world=world))
    statechart.add_node(
        node=(
            task := PerceptionTask(
                query=query, answered_by=PerceptionSource.WORLD_MODEL
            )
        )
    )

    with pytest.raises(NodesMissingContextExtensionsError) as raised:
        statechart.compiler.compile()

    assert raised.value.nodes_by_missing_extension == {RosContextExtension: [task]}


def test_perception_task_moves_the_detected_body(
    pr2_apartment_context, whole_scene_region, rclpy_node, robokudo_query_server
):
    """
    Answering the query inside the chart has to be worth as much as answering it between
    charts: the body ends up where the pipeline saw it.
    """
    world, view, extensions = pr2_apartment_context
    query = PerceptionQuery(Milk, whole_scene_region, view, world)
    task = PerceptionTask(query=query, answered_by=PerceptionSource.ROBOKUDO)

    build_perception_task(task, world, rclpy_node)
    run_perception_task(task)

    np.testing.assert_allclose(
        world.get_body_by_name("milk.stl").global_pose.position.to_np().flatten()[:3],
        PERCEIVED_MILK_POSITION,
        atol=1e-9,
    )


def test_a_source_that_sees_nothing_leaves_the_task_observing_false(
    pr2_apartment_context, empty_region, rclpy_node
) -> None:
    """
    Seeing nothing is an answer the plan can act on, so it has to reach the chart as a
    failed observation rather than as a raise that unwinds it.
    """
    world, view, extensions = pr2_apartment_context
    milk_body = world.get_body_by_name("milk.stl")
    spawned_pose = milk_body.global_pose.to_np()
    query = PerceptionQuery(Milk, empty_region, view, world)
    task = PerceptionTask(query=query, answered_by=PerceptionSource.WORLD_MODEL)
    build_perception_task(task, world, rclpy_node)

    task.on_start()

    assert task.on_tick() == ObservationStateValue.FALSE
    np.testing.assert_allclose(milk_body.global_pose.to_np(), spawned_pose, atol=1e-9)


@dataclass
class UnanswerablePerception(PerceptionInterface):
    """
    Source that cannot answer, standing in for any reason a query fails.

    Lets the test choose the failure a task has to surface, instead of arranging the
    conditions that would provoke it.
    """

    failure: BaseException
    """
    What answering the query raises.
    """

    def look_for(self, query: PerceptionQuery) -> list[Detection]:
        raise self.failure


def test_perception_task_reports_a_failed_query_as_itself(
    pr2_apartment_context, whole_scene_region, rclpy_node
):
    """
    A detection that could not be made must reach the plan as the failure it was, not as
    a motion that merely did not finish, so failure handling can tell the reasons apart.

    The source raises on the tick, which is the same way a
    :class:`~cramph.node.CancelStatechart` aborts a chart.
    """
    world, view, extensions = pr2_apartment_context
    query = PerceptionQuery(Milk, whole_scene_region, view, world)
    task = PerceptionTask(query=query, answered_by=PerceptionSource.WORLD_MODEL)
    build_perception_task(task, world, rclpy_node)
    task.perception_source = UnanswerablePerception(
        PerceptionSourceUnavailable(ROBOKUDO_QUERY_ACTION_NAME)
    )

    with pytest.raises(PerceptionSourceUnavailable):
        run_perception_task(task)


def test_perception_task_answers_its_query_only_once(
    pr2_apartment_context, whole_scene_region, rclpy_node, robokudo_query_server
):
    """
    The query is expensive, so a task that is ticked again after it answered must report
    what it already found instead of asking the pipeline a second time.
    """
    world, view, extensions = pr2_apartment_context
    query = PerceptionQuery(Milk, whole_scene_region, view, world)
    task = PerceptionTask(query=query, answered_by=PerceptionSource.ROBOKUDO)
    build_perception_task(task, world, rclpy_node)

    run_perception_task(task)
    assert task.on_tick() == ObservationStateValue.TRUE

    assert robokudo_query_server.received_types == ["milk"]


def receiving_world_kwargs(world: World) -> dict:
    """
    Build the deserialization keyword arguments a controller receiving a chart builds.

    :param world: The world the arriving chart is resolved against.
    :return: The tracker and world keyword arguments.
    """
    tracker = WorldEntityWithIDKwargsTracker.from_world(world)
    return {"world": world, **tracker.create_kwargs()}


def test_perception_task_survives_a_json_round_trip(
    pr2_apartment_context, whole_scene_region
):
    """
    On the real robot the chart is serialized to a controller holding its own copy of
    the world, so the query has to arrive pointing at that copy's entities rather than
    at the ones it was built from.

    Deserializing into a separate world is what makes this meaningful: resolving the robot
    and the region's frame by id can only be seen to work when the objects behind those
    ids are not the ones that were serialized.
    """
    world, view, extensions = pr2_apartment_context
    receiving_world = deepcopy(world)
    query = PerceptionQuery(Milk, whole_scene_region, view, world)
    task = PerceptionTask(query=query, answered_by=PerceptionSource.ROBOKUDO)

    restored = from_json(to_json(task), **receiving_world_kwargs(receiving_world))

    assert restored.answered_by == PerceptionSource.ROBOKUDO
    assert restored.query.semantic_annotation is Milk
    assert restored.query.world is receiving_world
    assert restored.query.robot is receiving_world.get_world_entity_with_id_by_id(
        view.id
    )
    assert restored.query.region.origin.reference_frame is receiving_world.root


def test_detect_action_reads_the_world_model_when_the_robot_is_simulated(
    pr2_apartment_context,
):
    """
    The action is written once and run in both worlds, so which source answers it is
    decided by the executor running the plan rather than by the plan itself.
    """
    world, view, extensions = pr2_apartment_context
    plan = DetectAction(technique=DetectionTechnique.TYPES, object_sem_annotation=Milk)

    tasks = [
        node
        for node in motion_nodes_of(plan, extensions)
        if isinstance(node, PerceptionTask)
    ]
    assert [type(task) for task in tasks] == [PerceptionTask]
    assert tasks[0].answered_by is PerceptionSource.WORLD_MODEL


def test_detect_action_reads_the_world_model_when_the_robot_is_physically_simulated(
    pr2_apartment_context,
):
    """
    A physically simulated world is still a simulated one: what is in it is known
    exactly, so there is no perception pipeline to ask.
    """
    world, view, extensions = pr2_apartment_context
    plan = DetectAction(technique=DetectionTechnique.TYPES, object_sem_annotation=Milk)

    [task] = [
        node
        for node in motion_nodes_in_physics_of(plan, extensions)
        if isinstance(node, PerceptionTask)
    ]
    assert task.answered_by is PerceptionSource.WORLD_MODEL


def test_detect_action_asks_robokudo_on_the_real_robot(pr2_apartment_context) -> None:
    """
    Only the real robot does not know what is in front of it, so only it asks its
    perception pipeline.
    """
    world, view, extensions = pr2_apartment_context
    plan = DetectAction(technique=DetectionTechnique.TYPES, object_sem_annotation=Milk)
    executor = robot_executor(extensions)

    executor.prepare(statechart_of(executor, plan))

    [task] = [node for node in plan.descendants if isinstance(node, PerceptionTask)]
    assert task.answered_by is PerceptionSource.ROBOKUDO


def test_perception_task_survives_a_chart_round_trip(
    pr2_apartment_context, whole_scene_region
):
    """
    What actually crosses to the controller is the whole motion state chart as JSON
    text, not the task on its own, so the trip is only proven by making it as the chart.

    Going through :func:`json.dumps` is part of the point: a value that survives
    ``to_json`` but is not JSON at all would pass a round trip that skipped the text.
    """
    world, view, extensions = pr2_apartment_context
    receiving_world = deepcopy(world)
    query = PerceptionQuery(Milk, whole_scene_region, view, world)
    chart = Statechart(context=StatechartContext(world=world))
    chart.add_node(
        node=(
            task := PerceptionTask(query=query, answered_by=PerceptionSource.ROBOKUDO)
        )
    )
    chart.add_node(node=EndMotion.when_true(node=task))

    restored_chart = Statechart.from_json(
        data=json.loads(json.dumps(chart.to_json())),
        context=StatechartContext(world=receiving_world),
        **receiving_world_kwargs(receiving_world),
    )

    restored_tasks = [
        node for node in restored_chart.nodes if isinstance(node, PerceptionTask)
    ]
    assert len(restored_tasks) == 1
    assert restored_tasks[0].answered_by == PerceptionSource.ROBOKUDO
    assert restored_tasks[0].query.world is receiving_world
    assert restored_tasks[
        0
    ].query.robot is receiving_world.get_world_entity_with_id_by_id(view.id)


def test_detection_in_a_chart_corrects_a_reach_planned_before_it(
    pr2_apartment_context, whole_scene_region, rclpy_node, robokudo_query_server
):
    """
    Why perception belongs in the chart at all: a reach compiled alongside the detection
    still binds its goal when it starts, so it follows the object to where the detection
    put it rather than to the pose the plan was expanded against.
    """
    world, view, extensions = pr2_apartment_context
    milk_body = world.get_body_by_name("milk.stl")
    query = PerceptionQuery(Milk, whole_scene_region, view, world)
    detection = PerceptionTask(query=query, answered_by=PerceptionSource.ROBOKUDO)
    reach = CartesianPosition(
        kinematic_chain=KinematicChain(
            root=world.root, tip=view.right_arm.end_effector.tool_frame
        ),
        goal_point=Point3(reference_frame=milk_body),
        name="MoveTCP",
    )
    statechart = build_perception_task(detection, world, rclpy_node)
    statechart.add_node(node=reach)
    reach.build()

    run_perception_task(detection)
    reach.on_start()

    np.testing.assert_allclose(
        reach.root_T_goal_reference_frame.position.evaluate().flatten()[:3],
        PERCEIVED_MILK_POSITION,
        atol=1e-9,
    )


# %% asking robokudo a query of its own


def test_robokudo_messages_are_only_required_for_an_actual_query(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """
    A missing RoboKudo message type prevents asking a query, not writing one.
    """

    def missing_message_type(identifier: str) -> type:
        """
        Fail like a lookup of a message type whose package is not installed.
        """
        raise ModuleNotFoundError(identifier)

    monkeypatch.setattr(perception_module, "get_message", missing_message_type)
    query = RoboKudoQuery(object_type="human")

    with pytest.raises(ModuleNotFoundError):
        query.to_object_designator()


@pytest.fixture
def query_for_a_waving_human() -> RoboKudoQuery:
    """
    A query that uses every field a pipeline such as GPSR reads.
    """
    return RoboKudoQuery(
        object_type="human",
        attributes=["waving"],
        colors=["red"],
        descriptions=["shirt"],
        location="kitchen",
    )


def test_robokudo_query_task_sends_the_whole_query(
    pr2_apartment_context, rclpy_node, robokudo_query_server, query_for_a_waving_human
):
    """
    A pipeline tells things apart by more than their type, so every field of the query
    has to reach it.
    """
    world, view, extensions = pr2_apartment_context
    task = RoboKudoQueryTask(query=query_for_a_waving_human)
    build_perception_task(task, world, rclpy_node)

    run_perception_task(task)

    [designator] = robokudo_query_server.received_designators
    assert designator.type == query_for_a_waving_human.object_type
    assert list(designator.attribute) == query_for_a_waving_human.attributes
    assert list(designator.color) == query_for_a_waving_human.colors
    assert list(designator.description) == query_for_a_waving_human.descriptions
    assert designator.location == query_for_a_waving_human.location


def test_robokudo_query_task_keeps_the_answer(
    pr2_apartment_context, rclpy_node, robokudo_query_server, query_for_a_waving_human
):
    """
    Later steps of a plan act on what the pipeline reported, so the answer stays with
    the task.
    """
    world, view, extensions = pr2_apartment_context
    task = RoboKudoQueryTask(query=query_for_a_waving_human)
    build_perception_task(task, world, rclpy_node)

    run_perception_task(task)

    assert [designator.type for designator in task.answer] == [
        report.class_label for report in robokudo_query_server.reports
    ]


def test_query_requests_one_frame_before_sending(
    pr2_apartment_context, rclpy_node, robokudo_query_server, query_for_a_waving_human
) -> None:
    """
    An optional camera supplies one frame before the query is sent.
    """
    world, view, extensions = pr2_apartment_context
    task = RoboKudoQueryTask(query=query_for_a_waving_human)
    chart = build_perception_task(task, world, rclpy_node)
    observed_queries = []

    def capture_frame() -> None:
        """
        Record how many queries arrived before the frame was requested.
        """
        observed_queries.append(len(robokudo_query_server.received_designators))

    chart.context.add_extension(
        extension=CameraFrameCapture(capture_frame=capture_frame)
    )
    run_perception_task(task)
    task.on_tick()

    assert observed_queries == [0]
    assert len(robokudo_query_server.received_designators) == 1


@dataclass(kw_only=True)
class CameraHeldByAnotherThread:
    """
    A camera whose frames are captured under a lock, as a running simulation's are.
    """

    lock: threading.Lock = field(default_factory=threading.Lock)
    """
    Held while a frame is captured.
    """

    def capture_frame(self) -> None:
        """
        Capture a frame under :attr:`lock`.
        """
        with self.lock:
            return None


def test_a_plan_tried_in_a_copy_of_the_world_captures_through_the_same_camera(
    cylinder_bot_world,
) -> None:
    """
    The camera belongs to the simulation, not to the world, so a capture rebound to a
    copy of the world still captures through it.
    """
    camera = CameraHeldByAnotherThread()
    capture = CameraFrameCapture(capture_frame=camera.capture_frame)

    rebound = deepcopy(cylinder_bot_world).rebind_world_entities(capture)

    assert rebound.capture_frame.__self__ is camera


def test_perception_task_requests_one_frame_before_asking(
    pr2_apartment_context, whole_scene_region, rclpy_node, robokudo_query_server
) -> None:
    """
    A detection asks about a frame of the camera taken for it, not an older one.
    """
    world, view, extensions = pr2_apartment_context
    query = PerceptionQuery(Milk, whole_scene_region, view, world)
    task = PerceptionTask(query=query, answered_by=PerceptionSource.ROBOKUDO)
    chart = build_perception_task(task, world, rclpy_node)
    observed_queries = []

    def capture_frame() -> None:
        """
        Record how many queries arrived before the frame was requested.
        """
        observed_queries.append(len(robokudo_query_server.received_designators))

    chart.context.add_extension(
        extension=CameraFrameCapture(capture_frame=capture_frame)
    )
    run_perception_task(task)
    task.on_tick()

    assert observed_queries == [0]
    assert len(robokudo_query_server.received_designators) == 1


def test_robokudo_query_task_fails_when_the_pipeline_reports_nothing(
    pr2_apartment_context, rclpy_node, query_server_reporting, query_for_a_waving_human
):
    """
    Seeing nothing is an answer the plan can act on, so it reaches the chart as a failed
    observation.
    """
    world, view, extensions = pr2_apartment_context
    query_server_reporting([])
    task = RoboKudoQueryTask(query=query_for_a_waving_human)
    build_perception_task(task, world, rclpy_node)

    task.on_start()

    assert task.on_tick() == ObservationStateValue.FALSE


def test_robokudo_query_task_survives_a_json_round_trip(
    pr2_apartment_context, query_for_a_waving_human
):
    """
    On the real robot the chart is serialized to the controller, so the query has to
    arrive whole.
    """
    world, view, extensions = pr2_apartment_context
    task = RoboKudoQueryTask(query=query_for_a_waving_human)

    restored = from_json(to_json(task), **receiving_world_kwargs(deepcopy(world)))

    assert restored.query == query_for_a_waving_human


# %% a failed detection inside a plan


def test_a_detection_that_sees_nothing_lets_the_next_alternative_run(
    pr2_apartment_context,
) -> None:
    """
    What a search is built on: a look that found nothing has to leave the plan able to
    run the next alternative, so the object is still found by the one that does see it.
    """
    world, view, extensions = pr2_apartment_context
    plan = TryInOrder(
        nodes=[
            not_seen := DetectAction(
                technique=DetectionTechnique.TYPES, object_sem_annotation=Bowl
            ),
            seen := DetectAction(
                technique=DetectionTechnique.TYPES, object_sem_annotation=Milk
            ),
        ]
    )

    run_plan(plan, extensions)

    assert not_seen.life_cycle_state == LifeCycleValue.FAILED
    assert seen.life_cycle_state == LifeCycleValue.SUCCEEDED


def test_a_detection_looks_only_inside_the_box_it_is_given(
    pr2_apartment_context, empty_region
) -> None:
    """
    A box handed to the detection replaces the robot's default view of the scene, so the
    milk the robot sees otherwise is not found outside it.
    """
    world, view, extensions = pr2_apartment_context
    detection = DetectAction(
        technique=DetectionTechnique.TYPES,
        object_sem_annotation=Milk,
        detection_box=empty_region,
    )

    with pytest.raises(MotionDidNotFinish):
        run_plan(detection, extensions)

    assert detection.life_cycle_state == LifeCycleValue.FAILED


def test_a_detection_without_a_box_looks_as_far_to_every_side_of_the_robot(
    pr2_apartment_context,
) -> None:
    """
    A camera may face any way from the base, so what it sees beside or behind the robot
    is not cut off by the box a detection looks in by default.
    """
    world, view, extensions = pr2_apartment_context
    [task] = [
        node
        for node in motion_nodes_of(
            DetectAction(
                technique=DetectionTechnique.TYPES, object_sem_annotation=Milk
            ),
            extensions,
        )
        if isinstance(node, PerceptionTask)
    ]
    distance = DetectAction.default_detection_distance / 2

    for x, y in [(distance, 0), (-distance, 0), (0, distance), (0, -distance)]:
        assert task.query.region.contains(
            Point3(x, y, distance, reference_frame=view.root)
        )


def test_a_detection_needs_an_object_type_or_a_box(pr2_apartment_context) -> None:
    """
    Without either, nothing says what the detection is looking for.
    """
    world, view, extensions = pr2_apartment_context

    with pytest.raises(DetectionTargetMissing):
        motion_nodes_of(DetectAction(technique=DetectionTechnique.TYPES), extensions)


# %% seats and the people on them


@pytest.fixture
def reported_region(pr2_apartment_context) -> Region:
    """
    A named seat place around the position the stand-in pipeline reports its objects at.
    """
    world, _, _ = pr2_apartment_context
    return RegionSpecification.box(
        "reported_region",
        Scale(0.5, 0.5, 0.5),
        parent_T_self=HomogeneousTransformationMatrix.from_xyz_rpy(
            *PERCEIVED_MILK_POSITION
        ),
    ).spawn(world)


def seat_report(occupied: bool, seat_place: Region | None = None) -> ReportedObject:
    """
    :param occupied: Whether the pipeline saw someone sitting on the seat.
    :param seat_place: The seat place of the world the pipeline identified the seat as,
        None for a seat it detected on its own.
    :return: A seat the stand-in pipeline reports at :data:`PERCEIVED_MILK_POSITION`.
    """
    return ReportedObject(
        "",
        PERCEIVED_MILK_POSITION,
        uid="" if seat_place is None else seat_place.name.name,
        attribute=[SeatQueryTerm.OCCUPIED if occupied else SeatQueryTerm.FREE],
    )


def run_seat_task(world: World, view, ros_node: Node) -> SeatPerceptionTask:
    """
    Build and run a seat task asking RoboKudo for the seats in view of ``view``.

    :return: The task that ran.
    """
    task = SeatPerceptionTask(robot=view, answered_by=PerceptionSource.ROBOKUDO)
    build_perception_task(task, world, ros_node)
    run_perception_task(task)
    return task


def test_a_person_seen_on_a_seat_place_is_seated_there(
    pr2_apartment_context, reported_region, rclpy_node, query_server_reporting
):
    world, view, extensions = pr2_apartment_context
    query_server_reporting([seat_report(occupied=True, seat_place=reported_region)])

    run_seat_task(world, view, rclpy_node)

    [occupant] = Human.get_instances_in_region(reported_region)
    np.testing.assert_allclose(
        occupant.root.global_pose.position.to_np().flatten()[:3],
        PERCEIVED_MILK_POSITION,
        atol=1e-9,
    )


def test_a_seat_place_seen_free_loses_the_person_it_held(
    pr2_apartment_context, reported_region, rclpy_node, query_server_reporting
):
    """
    A person who left a seat since it was last looked at must not keep it occupied.
    """
    world, view, extensions = pr2_apartment_context
    Human.get_annotation_specification(
        "earlier_occupant", BodySpecification("earlier_occupant")
    ).spawn(world, parent=reported_region)
    query_server_reporting([seat_report(occupied=False, seat_place=reported_region)])

    run_seat_task(world, view, rclpy_node)

    assert Human.get_instances_in_region(reported_region) == []


def test_a_person_on_a_seat_place_seen_occupied_stays(
    pr2_apartment_context, reported_region, rclpy_node, query_server_reporting
):
    """
    The person the world already holds on a seat seen occupied is kept, rather than
    replaced by a newly seated one.
    """
    world, view, extensions = pr2_apartment_context
    sitter = Human.get_annotation_specification(
        "sitter", BodySpecification("sitter")
    ).spawn(world, parent=reported_region)
    query_server_reporting([seat_report(occupied=True, seat_place=reported_region)])

    run_seat_task(world, view, rclpy_node)

    assert Human.get_instances_in_region(reported_region) == [sitter]


def test_people_off_the_reported_seats_are_left_alone(
    pr2_apartment_context, reported_region, rclpy_node, query_server_reporting
):
    world, view, extensions = pr2_apartment_context
    elsewhere = Human.get_annotation_specification(
        "elsewhere", BodySpecification("elsewhere")
    ).spawn(world)
    query_server_reporting([seat_report(occupied=False, seat_place=reported_region)])

    run_seat_task(world, view, rclpy_node)

    assert world.get_semantic_annotations_by_type(Human) == [elsewhere]


def test_a_detected_chair_is_added_with_a_seat_place_where_it_was_seen(
    pr2_apartment_context, rclpy_node, query_server_reporting
):
    world, view, extensions = pr2_apartment_context
    query_server_reporting([seat_report(occupied=False)])

    run_seat_task(world, view, rclpy_node)

    [chair] = world.get_semantic_annotations_by_type(Chair)
    [seat_place] = chair.seat_places
    np.testing.assert_allclose(
        seat_place.global_pose.position.to_np().flatten()[:3],
        PERCEIVED_MILK_POSITION,
        atol=1e-9,
    )


def test_a_detected_chair_reaches_a_copy_of_the_world_with_its_seat_place(
    pr2_apartment_context, rclpy_node, query_server_reporting
):
    """
    Other processes, such as the perception pipeline, find a chair added to the world
    together with its seat place.
    """
    world, view, extensions = pr2_apartment_context
    query_server_reporting([seat_report(occupied=False)])

    run_seat_task(world, view, rclpy_node)

    [chair] = world.get_semantic_annotations_by_type(Chair)
    copy = replayed(world)
    assert [
        seat_place.name
        for seat_place in copy.get_semantic_annotation_by_id(chair.id).seat_places
    ] == [seat_place.name for seat_place in chair.seat_places]


def test_a_person_seen_on_a_detected_chair_is_seated_on_it(
    pr2_apartment_context, rclpy_node, query_server_reporting
):
    world, view, extensions = pr2_apartment_context
    query_server_reporting([seat_report(occupied=True)])

    run_seat_task(world, view, rclpy_node)

    [chair] = world.get_semantic_annotations_by_type(Chair)
    [seat_place] = chair.seat_places
    assert len(Human.get_instances_in_region(seat_place)) == 1


def test_a_chair_seen_again_is_not_added_twice(
    pr2_apartment_context, rclpy_node, query_server_reporting
):
    """
    A chair reported where a chair of the world already has its seat place is that
    chair, so scanning a room twice does not double its chairs.
    """
    world, view, extensions = pr2_apartment_context
    query_server_reporting([seat_report(occupied=False)])

    run_seat_task(world, view, rclpy_node)
    run_seat_task(world, view, rclpy_node)

    assert len(world.get_semantic_annotations_by_type(Chair)) == 1


def test_the_seat_query_asks_for_seats(
    pr2_apartment_context, rclpy_node, query_server_reporting
):
    world, view, extensions = pr2_apartment_context
    server = query_server_reporting([])

    run_seat_task(world, view, rclpy_node)

    assert server.received_types == [SeatQueryTerm.SEAT]


def test_seat_task_survives_a_json_round_trip(pr2_apartment_context):
    world, view, extensions = pr2_apartment_context
    receiving_world = deepcopy(world)
    task = SeatPerceptionTask(robot=view, answered_by=PerceptionSource.ROBOKUDO)

    restored = from_json(to_json(task), **receiving_world_kwargs(receiving_world))

    assert type(restored) is SeatPerceptionTask
    assert restored.answered_by == PerceptionSource.ROBOKUDO
    assert restored.robot is receiving_world.get_world_entity_with_id_by_id(view.id)


def test_detect_seats_action_asks_robokudo_on_the_real_robot(
    pr2_apartment_context, reported_region
) -> None:
    world, view, extensions = pr2_apartment_context
    plan = DetectSeatsAction(
        look_targets=[Pose.from_xyz_rpy(reference_frame=reported_region)]
    )
    executor = robot_executor(extensions)
    executor.prepare(statechart_of(executor, plan))

    tasks = [node for node in plan.descendants if isinstance(node, SeatPerceptionTask)]
    assert [task.answered_by for task in tasks] == [PerceptionSource.ROBOKUDO]


# %% the pinch RoboKudo's doing-laundry engine records on the laundry in the shared world


class GraspAnswer(StrEnum):
    """
    How the stand-in doing-laundry engine answers a T-shirt pile query.
    """

    WITH_GRASP = "with_grasp"
    """
    It records its pinch on the laundry and answers with the grasp.
    """

    WITH_GRASP_RECORDED_LATER = "with_grasp_recorded_later"
    """
    It answers with the grasp and records the pinch only a moment later, as the
    engine's world updates can arrive after its answer.
    """

    WITHOUT_GRASP = "without_grasp"
    """
    It found no grasp and answers with no designators.
    """

    ABORTED = "aborted"
    """
    It aborts the query.
    """


@dataclass(kw_only=True)
class GraspRecordingQueryServer:
    """
    Action server standing in for RoboKudo's doing-laundry engine, answering each query
    once as its :attr:`answer` says, with a fixed pinch on laundry of the world it
    shares.
    """

    laundry: Cloth
    """
    The laundry in the shared world the pinch is recorded on.
    """

    world_T_grasp: HomogeneousTransformationMatrix
    """
    The pinch to record.
    """

    answer: GraspAnswer
    """
    How the server answers.
    """

    recording_delay: timedelta = field(default=timedelta(milliseconds=200))
    """
    How long after its answer the server records the pinch, when it records it later.
    """

    received_queries: list[str] = field(default_factory=list)
    """
    The names of the queries the server received, in order.
    """

    node: Node = field(init=False)
    """
    The node the server lives on.
    """

    server: ActionServer = field(init=False)
    """
    The query action server.
    """

    executor: MultiThreadedExecutor = field(init=False)
    """
    The executor serving the queries.
    """

    thread: threading.Thread = field(init=False)
    """
    The thread spinning :attr:`executor`.
    """

    def __post_init__(self) -> None:
        self.node = rclpy.create_node("doing_laundry_stand_in")
        self.server = ActionServer(
            self.node,
            get_action(DoingLaundryInterface.QUERY_ACTION_TYPE),
            ROBOKUDO_QUERY_ACTION_NAME,
            self.answer_query,
            callback_group=ReentrantCallbackGroup(),
        )
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def record_pinch(self) -> None:
        """
        Record :attr:`world_T_grasp` as the pinch on :attr:`laundry`.
        """
        with self.laundry._world.modify_world():
            self.laundry.update_pinch_pose(pinch_pose=self.world_T_grasp.pose)

    @called_positionally
    def answer_query(self, goal_handle: ServerGoalHandle) -> Any:
        """
        Answer the query once as :attr:`answer` says.

        :param goal_handle: The query.
        :return: The query's result.
        """
        from geometry_msgs.msg import PoseStamped
        from robokudo_msgs.msg import ObjectDesignator

        self.received_queries.append(goal_handle.request.query)
        result = get_action(DoingLaundryInterface.QUERY_ACTION_TYPE).Result()
        if self.answer is GraspAnswer.ABORTED:
            goal_handle.abort()
            return result
        if self.answer is GraspAnswer.WITH_GRASP:
            self.record_pinch()
        if self.answer is GraspAnswer.WITH_GRASP_RECORDED_LATER:
            threading.Timer(
                self.recording_delay.total_seconds(), self.record_pinch
            ).start()
        if self.answer is not GraspAnswer.WITHOUT_GRASP:
            result.res = [ObjectDesignator(pose=[PoseStamped()])]
        goal_handle.succeed()
        return result

    def stop(self) -> None:
        """
        Shut the server down.
        """
        self.server.destroy()
        self.executor.shutdown()
        self.thread.join(timeout=2.0)
        self.node.destroy_node()


@pytest.fixture
def doing_laundry_engine(rclpy_node, laundry, recorded_grasp):
    """
    Start a stand-in doing-laundry engine answering as a test asks it to, with the
    recorded grasp as its pinch on the laundry.
    """
    pytest.importorskip("robokudo_msgs")
    started = []

    def start(answer: GraspAnswer) -> GraspRecordingQueryServer:
        """
        :param answer: How the engine answers.
        :return: The started engine.
        """
        server = GraspRecordingQueryServer(
            laundry=laundry, world_T_grasp=recorded_grasp, answer=answer
        )
        started.append(server)
        return server

    yield start
    for server in started:
        server.stop()


@pytest.fixture
def recorded_grasp(laundry: Cloth) -> HomogeneousTransformationMatrix:
    """
    :return: A pinch on the laundry, in its world frame.
    """
    return HomogeneousTransformationMatrix.from_xyz_rpy(
        x=0.6, y=0.1, z=0.35, yaw=0.3, reference_frame=laundry._world.root
    )


def tick_until_observed(
    node: StatechartNode, timeout: timedelta = timedelta(seconds=10)
) -> ObservationStateValue:
    """
    Tick a started node until it observes something, as its chart would.

    :param node: The started node.
    :param timeout: How long to tick before the test fails.
    :return: The node's first observation.
    """
    deadline = time.monotonic() + timeout.total_seconds()
    while (observation := node.on_tick()) is None:
        if time.monotonic() > deadline:
            pytest.fail(f"{node} observed nothing within {timeout}")
        time.sleep(0.01)
    return observation


def test_the_pinch_the_engine_records_on_the_laundry_is_observed(
    laundry, recorded_grasp, rclpy_node, doing_laundry_engine
) -> None:
    """
    The node succeeds once the engine recorded its pinch on the laundry.
    """
    doing_laundry_engine(answer=GraspAnswer.WITH_GRASP)
    node = LaundryGraspPerception(laundry=laundry)
    build_perception_task(node, laundry._world, rclpy_node)

    node.on_start()

    assert tick_until_observed(node) == ObservationStateValue.TRUE
    assert laundry.pinch_pose.to_np().flatten().tolist() == (
        pytest.approx(recorded_grasp.to_np().flatten().tolist())
    )


def test_a_camera_frame_is_published_on_every_tick_after_the_query_is_sent(
    laundry, rclpy_node, doing_laundry_engine
) -> None:
    """
    The engine reads a frame for its query, so a camera that publishes only when asked
    is asked on every tick after the one sending the query.
    """
    doing_laundry_engine(answer=GraspAnswer.ABORTED)
    node = LaundryGraspPerception(laundry=laundry)
    chart = build_perception_task(node, laundry._world, rclpy_node)
    published_frames = []
    chart.context.add_extension(
        extension=CameraFrameCapture(capture_frame=lambda: published_frames.append(1))
    )

    node.on_start()
    node.on_tick()
    assert published_frames == []
    later_ticks = 3
    for _ in range(later_ticks):
        node.on_tick()

    assert len(published_frames) == later_ticks


def test_a_pinch_recorded_before_the_query_is_not_taken_for_its_answer(
    laundry, recorded_grasp, rclpy_node, doing_laundry_engine
) -> None:
    """
    A pinch the laundry held before the query was sent is not the engine's answer, so a
    query ended without a new pinch fails the node.
    """
    with laundry._world.modify_world():
        laundry.update_pinch_pose(pinch_pose=recorded_grasp.pose)
    doing_laundry_engine(answer=GraspAnswer.ABORTED)
    node = LaundryGraspPerception(laundry=laundry)
    build_perception_task(node, laundry._world, rclpy_node)

    node.on_start()

    assert tick_until_observed(node) == ObservationStateValue.FALSE


def test_the_engine_is_asked_for_its_t_shirt_pile_grasp(
    laundry, recorded_grasp, rclpy_node, doing_laundry_engine
) -> None:
    """
    The pinch on the laundry is what the engine records after the T-shirt pile query.
    """
    engine = doing_laundry_engine(answer=GraspAnswer.WITH_GRASP)
    node = LaundryGraspPerception(laundry=laundry)
    build_perception_task(node, laundry._world, rclpy_node)

    node.on_start()
    tick_until_observed(node)

    assert engine.received_queries == [DoingLaundryInterface.T_SHIRT_PILE_QUERY]


def test_a_pinch_recorded_after_the_answer_is_waited_for(
    laundry, recorded_grasp, rclpy_node, doing_laundry_engine
) -> None:
    """
    The engine's world updates may arrive after its answer, so the node waits for the
    pinch instead of failing when the answer arrives first.
    """
    doing_laundry_engine(answer=GraspAnswer.WITH_GRASP_RECORDED_LATER)
    node = LaundryGraspPerception(laundry=laundry)
    build_perception_task(node, laundry._world, rclpy_node)

    node.on_start()

    assert tick_until_observed(node) == ObservationStateValue.TRUE
    assert laundry.pinch_pose.to_np().flatten().tolist() == (
        pytest.approx(recorded_grasp.to_np().flatten().tolist())
    )


def test_an_answer_without_a_grasp_fails_the_node(
    laundry, rclpy_node, doing_laundry_engine
) -> None:
    """
    An engine that found no grasp in its frame answers with none, which fails the node.
    """
    doing_laundry_engine(answer=GraspAnswer.WITHOUT_GRASP)
    node = LaundryGraspPerception(laundry=laundry)
    build_perception_task(node, laundry._world, rclpy_node)

    node.on_start()

    assert tick_until_observed(node) == ObservationStateValue.FALSE
    assert laundry.pinch_pose is None


def test_an_aborted_query_fails_the_node(
    laundry, rclpy_node, doing_laundry_engine
) -> None:
    """
    A query the engine aborts fails the node, instead of leaving it waiting for a pinch
    that never comes.
    """
    doing_laundry_engine(answer=GraspAnswer.ABORTED)
    node = LaundryGraspPerception(laundry=laundry)
    build_perception_task(node, laundry._world, rclpy_node)

    node.on_start()

    assert tick_until_observed(node) == ObservationStateValue.FALSE
    assert laundry.pinch_pose is None


def test_a_missing_doing_laundry_engine_is_reported(laundry, rclpy_node) -> None:
    """
    Without the engine the node gives up when it would send its query, instead of
    waiting forever.
    """
    pytest.importorskip("robokudo_msgs")
    node = LaundryGraspPerception(laundry=laundry, server_timeout=timedelta(seconds=1))
    build_perception_task(node, laundry._world, rclpy_node)
    node.on_start()

    with pytest.raises(PerceptionSourceUnavailable):
        node.on_tick()


# %% finding the laundry basket RoboKudo's doing-laundry engine records


def record_basket(
    *, world: World, name: str, world_root_T_basket: HomogeneousTransformationMatrix
) -> LaundryBasket:
    """
    :return: A laundry basket recorded in ``world`` as the engine records one, standing
        free.
    """
    with world.modify_world():
        return LaundryBasket.create_with_new_body_in_world(
            name=name,
            world=world,
            world_root_T_self=world_root_T_basket,
            parent_connection_specification=Connection6DoFSpecification(),
        )


@pytest.fixture
def recorded_basket(cylinder_bot_world: World) -> LaundryBasket:
    """
    :return: A laundry basket the engine recorded beside the robot, turned away from the
        axes of the world.
    """
    return record_basket(
        world=cylinder_bot_world,
        name="laundry_basket",
        world_root_T_basket=HomogeneousTransformationMatrix.from_xyz_rpy(
            x=2.0, y=-1.0, z=0.125, yaw=0.5
        ),
    )


def started_basket_search(world: World, ros_node: Node) -> LaundryBasketPerception:
    """
    :param world: The world shared with the engine.
    :param ros_node: Node the engine is reached through.
    :return: A started node finding the basket in `world`.
    """
    node = LaundryBasketPerception()
    build_perception_task(node, world, ros_node)
    node.on_start()
    return node


def test_the_basket_recorded_nearest_where_the_engine_saw_one_is_found(
    recorded_basket, rclpy_node, query_server_reporting
) -> None:
    """
    Of the baskets recorded in the world, the one nearest to where the engine saw a
    basket is found.
    """
    world = recorded_basket._world
    record_basket(
        world=world,
        name="earlier_laundry_basket",
        world_root_T_basket=HomogeneousTransformationMatrix.from_xyz_rpy(
            x=0.5, y=1.0, z=0.125
        ),
    )
    query_server_reporting(
        [ReportedObject(class_label="laundry basket", position=(2.05, -0.95, 0.13))]
    )
    node = started_basket_search(world, rclpy_node)

    assert tick_until_observed(node) == ObservationStateValue.TRUE
    assert node.found_basket is recorded_basket


def test_the_found_basket_stays_where_the_engine_recorded_it(
    recorded_basket, rclpy_node, query_server_reporting
) -> None:
    """
    The engine placed the basket where it saw it, so finding it does not move it.
    """
    expected_pose = recorded_basket.root.global_pose.to_np()
    query_server_reporting(
        [ReportedObject(class_label="laundry basket", position=(2.05, -0.95, 0.13))]
    )
    node = started_basket_search(recorded_basket._world, rclpy_node)

    tick_until_observed(node)

    np.testing.assert_allclose(
        recorded_basket.root.global_pose.to_np(), expected_pose, atol=1e-9
    )


def test_a_basket_recorded_after_the_engine_answered_is_found(
    cylinder_bot_world, rclpy_node, query_server_reporting
) -> None:
    """
    The engine's world update may arrive after its answer, so the node waits for the
    basket to be recorded.
    """
    query_server_reporting(
        [ReportedObject(class_label="laundry basket", position=(2.0, -1.0, 0.13))]
    )
    node = started_basket_search(cylinder_bot_world, rclpy_node)
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        assert node.on_tick() is None
        time.sleep(0.01)

    basket = record_basket(
        world=cylinder_bot_world,
        name="laundry_basket",
        world_root_T_basket=HomogeneousTransformationMatrix.from_xyz_rpy(
            x=2.0, y=-1.0, z=0.125
        ),
    )

    assert tick_until_observed(node) == ObservationStateValue.TRUE
    assert node.found_basket is basket


def test_a_basket_recorded_elsewhere_is_not_taken_for_the_one_still_being_recorded(
    cylinder_bot_world, rclpy_node, query_server_reporting
) -> None:
    """
    The engine records each basket it saw in a world update of its own, so a basket
    recorded far from where the closest basket was seen leaves the node waiting for the
    closest one.
    """
    query_server_reporting(
        [ReportedObject(class_label="laundry basket", position=(2.0, -1.0, 0.13))]
    )
    record_basket(
        world=cylinder_bot_world,
        name="farther_laundry_basket",
        world_root_T_basket=HomogeneousTransformationMatrix.from_xyz_rpy(
            x=4.0, y=-1.0, z=0.125
        ),
    )
    node = started_basket_search(cylinder_bot_world, rclpy_node)
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        assert node.on_tick() is None
        time.sleep(0.01)

    basket = record_basket(
        world=cylinder_bot_world,
        name="laundry_basket",
        world_root_T_basket=HomogeneousTransformationMatrix.from_xyz_rpy(
            x=2.0, y=-1.0, z=0.125
        ),
    )

    assert tick_until_observed(node) == ObservationStateValue.TRUE
    assert node.found_basket is basket


def test_the_engine_is_asked_for_the_laundry_baskets_in_view(
    recorded_basket, rclpy_node, query_server_reporting
) -> None:
    """
    The baskets are what the engine answers the find-basket query with.
    """
    engine = query_server_reporting(
        [ReportedObject(class_label="laundry basket", position=(2.05, -0.95, 0.13))]
    )
    node = started_basket_search(recorded_basket._world, rclpy_node)

    tick_until_observed(node)

    assert engine.received_queries == [DoingLaundryInterface.FIND_BASKET_QUERY]


def test_finding_no_basket_fails_the_node(
    recorded_basket, rclpy_node, query_server_reporting
) -> None:
    """
    Where the engine sees no basket, the node fails without a basket, even if one is
    recorded from earlier.
    """
    query_server_reporting([])
    node = started_basket_search(recorded_basket._world, rclpy_node)

    assert tick_until_observed(node) == ObservationStateValue.FALSE
    assert node.found_basket is None
