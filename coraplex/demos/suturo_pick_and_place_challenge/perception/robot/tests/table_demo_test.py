"""
Tests of the table demo and what it shares with the shelf choice demo: where an object
stands, what the robot says, the robot's voice, a run in kinematic simulation with
RoboKudo mocked, and the YOLO weights and the meshes where present.

Run it from the ``suturo_pick_and_place_challenge`` folder, with ROS 2 and the ROS
workspace sourced::

    python -m pytest perception/robot/tests/table_demo_test.py
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from ament_index_python.packages import get_packages_with_prefixes
from coraplex.perception import RoboKudoQuerying
from coraplex.plans.executors import KinematicallySimulatedPlanExecutor
from geometry_msgs.msg import Point, PoseStamped
from geometry_msgs.msg import Pose as PoseMessage
from krrood.patterns.called_positionally import called_positionally
from krrood.patterns.classproperty import classproperty
from krrood.patterns.path_enumeration import PathEnumeration
from krrood_spatial_math.spatial_types import Pose
from robokudo_msgs.msg import ObjectDesignator
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.semantic_annotations import Food
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import FixedConnection
from semantic_digital_twin.world_description.geometry import Mesh
from std_msgs.msg import Header
from typing_extensions import Any
from ultralytics import YOLO

from perception.robot import table_demo as demo
from perception.robokudo_pipeline.textured_objects import TexturedObject
from perception.robokudo_pipeline.yolo_weights import ModelFile
from perception.surfaces import HorizontalRegion, LocatedObject
from perception.seen_objects import SeenObjectPose

# %% where an object stands


@pytest.mark.parametrize(
    ("horizontal_fraction", "region"),
    [
        (0.0, HorizontalRegion.LEFT),
        (0.3, HorizontalRegion.LEFT),
        (0.4, HorizontalRegion.MIDDLE),
        (0.6, HorizontalRegion.MIDDLE),
        (0.7, HorizontalRegion.RIGHT),
        (1.0, HorizontalRegion.RIGHT),
    ],
)
def test_width_is_divided_into_thirds(
    horizontal_fraction: float, region: HorizontalRegion
) -> None:
    """
    A width is divided into a left, a middle and a right third.
    """
    assert (
        HorizontalRegion.from_horizontal_fraction(
            horizontal_fraction=horizontal_fraction
        )
        == region
    )


# %% what is said about the table


def test_table_objects_are_named_with_where_they_stand() -> None:
    """
    Each object on the table is named from left to right with the third it stands in.
    """
    sentence = demo.TableDemonstration().describe_surface(
        surface_number=1,
        objects=[
            LocatedObject(class_name="cup_small", region=HorizontalRegion.LEFT),
            LocatedObject(class_name="apple", region=HorizontalRegion.MIDDLE),
            LocatedObject(class_name="cup_small", region=HorizontalRegion.RIGHT),
        ],
    )
    assert sentence == (
        f"I see a cup small {HorizontalRegion.LEFT}, "
        f"an apple {HorizontalRegion.MIDDLE} "
        f"and a cup small {HorizontalRegion.RIGHT}."
    )


def test_empty_table_is_said_to_hold_no_objects() -> None:
    """
    An empty table is said to hold no objects.
    """
    assert (
        demo.TableDemonstration().describe_surface(surface_number=1, objects=[])
        == "I do not see any objects."
    )


# %% running the demo


class StandInMesh(PathEnumeration):
    """
    Meshes of the coraplex resources that stand in for those of ``iai_objects``, which
    only the robot's laptop has.
    """

    SODA = (
        Path(__file__).resolve().parents[5]
        / "resources"
        / "objects"
        / "Static_CokeBottle.stl"
    )


def stand_in_mesh_bottom_height() -> float:
    """
    :return: How far the bottom of :attr:`StandInMesh.SODA` lies above its origin, in
        meters.
    """
    return Mesh(filename=str(StandInMesh.SODA)).local_frame_bounding_box.min_z


def designator_in_front(
    *,
    object_type: str,
    frame_id: str,
    distance: float,
    leftward_offset: float,
    height: float,
) -> ObjectDesignator:
    """
    :param object_type: The class RoboKudo answers the object with.
    :param frame_id: The frame of the robot's base.
    :param distance: How far in front of the robot's base the object stands.
    :param leftward_offset: How far left of the robot's base the object stands.
    :param height: How high above the floor the object's center is.
    :return: The designator RoboKudo answers the object with.
    """
    return ObjectDesignator(
        type=object_type,
        pose=[
            PoseStamped(
                header=Header(frame_id=frame_id),
                pose=PoseMessage(
                    position=Point(x=distance, y=leftward_offset, z=height)
                ),
            )
        ],
    )


@dataclass(kw_only=True)
class SimulatedRun:
    """
    One run of the demo in kinematic simulation, with RoboKudo and the robot's voice
    mocked.
    """

    demonstration: demo.TableDemonstration
    """
    The demonstration that ran.
    """

    world: World
    """
    The world the demonstration ran in.
    """

    requests: list[ObjectDesignator] = field(default_factory=list)
    """
    What RoboKudo was asked for, in order.
    """

    sentences: list[str] = field(default_factory=list)
    """
    What the robot said, in order.
    """


@pytest.fixture(scope="module")
def simulated_run() -> SimulatedRun:
    """
    :return: The demo run once in kinematic simulation, RoboKudo answering with a
        cup on the left of the table, a Fanta can on its right and an object without a
        pose.
    """
    demonstration = demo.TableDemonstration(
        executor_type=KinematicallySimulatedPlanExecutor
    )
    world = demonstration.acquire_world()
    run = SimulatedRun(demonstration=demonstration, world=world)
    [hsrb] = world.get_semantic_annotations_by_type(HSRB)
    [table] = demonstration.surfaces
    seen_objects = [
        designator_in_front(
            object_type="cup_small",
            frame_id=hsrb.root.name.name,
            distance=demonstration.look_target_distance,
            leftward_offset=demonstration.surface_width / 3,
            height=table.height + demonstration.look_height_above_surface,
        ),
        designator_in_front(
            object_type=TexturedObject.SODA_FANTA_CAN_ZERO,
            frame_id=hsrb.root.name.name,
            distance=demonstration.look_target_distance,
            leftward_offset=-demonstration.surface_width / 3,
            height=table.height + demonstration.look_height_above_surface,
        ),
        ObjectDesignator(type="apple"),
    ]

    def answer(querying: RoboKudoQuerying, requested: ObjectDesignator) -> Any:
        """
        Records ``requested`` and answers with :obj:`seen_objects`.
        """
        run.requests.append(requested)
        return seen_objects

    with pytest.MonkeyPatch.context() as monkeypatch:
        monkeypatch.setattr(TexturedObject, "mesh_file", StandInMesh.SODA)
        monkeypatch.setattr(RoboKudoQuerying, "ask", answer)
        monkeypatch.setattr(
            demo.SayWhatIsSeenDemonstration,
            "say",
            lambda demonstration_saying, sentence: run.sentences.append(sentence),
        )
        demonstration.perform_plan(world)
    demonstration.tear_down()
    return run


def test_robot_looks_at_the_table_in_front_of_it(simulated_run: SimulatedRun) -> None:
    """
    The head camera points at the spot above the table in front of the robot.
    """
    world = simulated_run.world
    demonstration = simulated_run.demonstration
    [hsrb] = world.get_semantic_annotations_by_type(HSRB)
    [table] = demonstration.surfaces
    camera = hsrb.get_default_camera()
    look_target = Pose.from_xyz_rpy(
        x=demonstration.look_target_distance,
        z=table.height + demonstration.look_height_above_surface,
        reference_frame=hsrb.root,
    )
    camera_P_target = world.transform(look_target.position, camera.root).to_np()[:3]
    camera_V_forward = camera.viewing_direction.to_np()[:3]
    np.testing.assert_allclose(
        camera_P_target / np.linalg.norm(camera_P_target),
        camera_V_forward / np.linalg.norm(camera_V_forward),
        atol=0.02,
    )


def test_robokudo_is_asked_once_for_any_object(simulated_run: SimulatedRun) -> None:
    """
    RoboKudo is asked once, for any object.
    """
    assert simulated_run.requests == [ObjectDesignator()]


def test_robot_says_the_posed_objects_on_the_table(
    simulated_run: SimulatedRun,
) -> None:
    """
    The robot names the posed objects on the table and leaves out those without a pose.
    """
    assert simulated_run.sentences == [
        simulated_run.demonstration.describe_surface(
            surface_number=1,
            objects=[
                LocatedObject(class_name="cup_small", region=HorizontalRegion.LEFT),
                LocatedObject(
                    class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
                    region=HorizontalRegion.RIGHT,
                ),
            ],
        )
    ]


# %% logging where the objects stand


def test_posed_object_is_described_at_its_world_position(
    simulated_run: SimulatedRun,
) -> None:
    """
    A posed object is logged with its position in the world.
    """
    world = simulated_run.world
    [hsrb] = world.get_semantic_annotations_by_type(HSRB)
    robot_T_object = Pose.from_xyz_rpy(x=1.0, z=0.8, reference_frame=hsrb.root)
    position = (
        world.transform(robot_T_object, world.root)
        .position.to_np()[:3]
        .round(3)
        .tolist()
    )
    description = demo.SayWhatIsSeenDemonstration.describe_world_positions(
        world=world,
        seen_object_poses=[
            SeenObjectPose(
                class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
                robot_T_object=robot_T_object,
            )
        ],
    )
    assert description == (
        f"RoboKudo poses: ['{TexturedObject.SODA_FANTA_CAN_ZERO} at {position}']"
    )


def test_object_without_pose_is_left_out(simulated_run: SimulatedRun) -> None:
    """
    An object RoboKudo answered without a pose gets no pose.
    """
    assert (
        SeenObjectPose.from_designators(
            world=simulated_run.world,
            designators=[ObjectDesignator(type="apple")],
            robot_base=simulated_run.world.root,
        )
        == []
    )


# %% the textured objects in the world


def test_seen_textured_object_stands_on_the_table_where_it_was_seen(
    simulated_run: SimulatedRun,
) -> None:
    """
    A textured object RoboKudo posed stands in the world with the category
    :mod:`semantic_digital_twin` knows, where it was seen, its bottom on the table.
    """
    world = simulated_run.world
    demonstration = simulated_run.demonstration
    [hsrb] = world.get_semantic_annotations_by_type(HSRB)
    [table] = demonstration.surfaces
    [fanta] = [
        annotation
        for annotation in world.get_semantic_annotations_by_type(Food)
        if annotation.name.name == TexturedObject.SODA_FANTA_CAN_ZERO
    ]
    expected_position = world.transform(
        Pose.from_xyz_rpy(
            x=demonstration.look_target_distance,
            y=-demonstration.surface_width / 3,
            z=table.height - stand_in_mesh_bottom_height(),
            reference_frame=hsrb.root,
        ),
        world.root,
    ).position.to_np()[:3]
    np.testing.assert_allclose(
        fanta.root.global_pose.position.to_np()[:3], expected_position, atol=1e-6
    )


def test_object_without_a_mesh_is_not_put_into_the_world(
    simulated_run: SimulatedRun,
) -> None:
    """
    An object that is not textured, whose size is unknown, is left out of the world.
    """
    assert not simulated_run.world.is_kinematic_structure_entity_in_world_by_name(
        "cup_small"
    )


def test_seen_again_the_textured_object_is_moved_instead_of_duplicated(
    simulated_run: SimulatedRun, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    Seeing a textured object that already stands in the world moves it to where it is
    seen now.
    """
    world = simulated_run.world
    [hsrb] = world.get_semantic_annotations_by_type(HSRB)
    [table] = simulated_run.demonstration.surfaces
    robot_T_object = Pose.from_xyz_rpy(
        x=0.8,
        y=0.1,
        z=table.height - stand_in_mesh_bottom_height(),
        reference_frame=hsrb.root,
    )
    monkeypatch.setattr(TexturedObject, "mesh_file", StandInMesh.SODA)
    simulated_run.demonstration.place_textured_objects_in_world(
        world=world,
        seen_object_poses=[
            SeenObjectPose(
                class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
                robot_T_object=robot_T_object,
            )
        ],
    )
    fantas = [
        annotation
        for annotation in world.get_semantic_annotations_by_type(Food)
        if annotation.name.name == TexturedObject.SODA_FANTA_CAN_ZERO
    ]
    assert len(fantas) == 1
    np.testing.assert_allclose(
        fantas[0].root.global_pose.position.to_np()[:3],
        world.transform(robot_T_object, world.root).position.to_np()[:3],
        atol=1e-6,
    )


def test_held_textured_object_stays_in_the_hand(
    simulated_run: SimulatedRun, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    A textured object the robot holds stays where the hand holds it when it is seen.
    """
    world = simulated_run.world
    [hsrb] = world.get_semantic_annotations_by_type(HSRB)
    [arm] = hsrb.all_arms
    hand = arm.end_effector.root
    fanta = world.get_kinematic_structure_entity_by_name(
        TexturedObject.SODA_FANTA_CAN_ZERO
    )
    with world.modify_world():
        world.remove_connection(fanta.parent_connection)
        world.add_connection(FixedConnection(parent=hand, child=fanta))
    hand_T_fanta = world.transform(fanta.global_pose, hand).to_np()
    monkeypatch.setattr(TexturedObject, "mesh_file", StandInMesh.SODA)
    simulated_run.demonstration.place_textured_objects_in_world(
        world=world,
        seen_object_poses=[
            SeenObjectPose(
                class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
                robot_T_object=Pose.from_xyz_rpy(x=2.0, reference_frame=hsrb.root),
            )
        ],
    )
    np.testing.assert_allclose(
        world.transform(fanta.global_pose, hand).to_np(), hand_T_fanta, atol=1e-6
    )


def test_tilted_object_is_stood_upright_on_the_table(
    simulated_run: SimulatedRun, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    An object posed tilted and hovering above the table stands upright on it, turned
    only about the vertical as it was seen.
    """
    world = simulated_run.world
    demonstration = simulated_run.demonstration
    [hsrb] = world.get_semantic_annotations_by_type(HSRB)
    [table] = demonstration.surfaces
    monkeypatch.setattr(TexturedObject, "mesh_file", StandInMesh.SODA)
    standing_pose = demonstration.compute_standing_pose(
        seen_object_pose=SeenObjectPose(
            class_name=TexturedObject.SODA_FANTA_CAN_ZERO,
            robot_T_object=Pose.from_xyz_rpy(
                x=1.0,
                y=0.1,
                z=table.height + 0.12,
                roll=0.2,
                pitch=-0.1,
                yaw=0.5,
                reference_frame=hsrb.root,
            ),
        ),
        textured_object=TexturedObject.SODA_FANTA_CAN_ZERO,
    )
    np.testing.assert_allclose(
        standing_pose.to_np(),
        Pose.from_xyz_rpy(
            x=1.0,
            y=0.1,
            z=table.height - stand_in_mesh_bottom_height(),
            yaw=0.5,
            reference_frame=hsrb.root,
        ).to_np(),
        atol=1e-6,
    )


def place_on_table(
    *,
    simulated_run: SimulatedRun,
    textured_object: TexturedObject,
    height_above_table: float,
) -> None:
    """
    Puts ``textured_object`` into the world of ``simulated_run`` in front of the robot,
    its origin ``height_above_table`` above the table.
    """
    world = simulated_run.world
    [hsrb] = world.get_semantic_annotations_by_type(HSRB)
    [table] = simulated_run.demonstration.surfaces
    simulated_run.demonstration.place_textured_objects_in_world(
        world=world,
        seen_object_poses=[
            SeenObjectPose(
                class_name=textured_object,
                robot_T_object=Pose.from_xyz_rpy(
                    x=1.0,
                    z=table.height + height_above_table,
                    reference_frame=hsrb.root,
                ),
            )
        ],
    )


def test_object_no_longer_seen_on_the_table_is_removed(
    simulated_run: SimulatedRun, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    A textured object on the table that the robot no longer sees there is removed.
    """
    monkeypatch.setattr(TexturedObject, "mesh_file", StandInMesh.SODA)
    place_on_table(
        simulated_run=simulated_run,
        textured_object=TexturedObject.SUGAR_DOMINO_BOX,
        height_above_table=0.1,
    )
    [table] = simulated_run.demonstration.surfaces
    simulated_run.demonstration.remove_unseen_textured_objects(
        world=simulated_run.world, seen_object_poses=[], viewed_surface=table
    )
    assert not simulated_run.world.is_kinematic_structure_entity_in_world_by_name(
        TexturedObject.SUGAR_DOMINO_BOX
    )


def test_object_below_the_viewed_surface_stays(
    simulated_run: SimulatedRun, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    A textured object that does not stand on the surface the robot looks at stays,
    though the robot does not see it.
    """
    monkeypatch.setattr(TexturedObject, "mesh_file", StandInMesh.SODA)
    place_on_table(
        simulated_run=simulated_run,
        textured_object=TexturedObject.MUSTARD_FRENCHS_BOTTLE,
        height_above_table=-0.4,
    )
    [table] = simulated_run.demonstration.surfaces
    simulated_run.demonstration.remove_unseen_textured_objects(
        world=simulated_run.world, seen_object_poses=[], viewed_surface=table
    )
    assert simulated_run.world.is_kinematic_structure_entity_in_world_by_name(
        TexturedObject.MUSTARD_FRENCHS_BOTTLE
    )


def test_held_object_no_longer_seen_stays_in_the_hand(
    simulated_run: SimulatedRun, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    A textured object the robot holds stays, though the robot does not see it on the
    table.
    """
    world = simulated_run.world
    [hsrb] = world.get_semantic_annotations_by_type(HSRB)
    [arm] = hsrb.all_arms
    monkeypatch.setattr(TexturedObject, "mesh_file", StandInMesh.SODA)
    place_on_table(
        simulated_run=simulated_run,
        textured_object=TexturedObject.MAYONNAISE_REMIA_BOTTLE,
        height_above_table=0.1,
    )
    mayonnaise = world.get_kinematic_structure_entity_by_name(
        TexturedObject.MAYONNAISE_REMIA_BOTTLE
    )
    with world.modify_world():
        world.remove_connection(mayonnaise.parent_connection)
        world.add_connection(
            FixedConnection(parent=arm.end_effector.root, child=mayonnaise)
        )
    [table] = simulated_run.demonstration.surfaces
    simulated_run.demonstration.remove_unseen_textured_objects(
        world=world, seen_object_poses=[], viewed_surface=table
    )
    assert world.is_kinematic_structure_entity_in_world_by_name(
        TexturedObject.MAYONNAISE_REMIA_BOTTLE
    )


# %% saying a sentence


@dataclass(kw_only=True)
class SentenceAwaitingSpeechEngine:
    """
    A speech engine serving the talk request action that records each sentence it is
    asked to say, and whether the caller waited for it to be said.
    """

    said_sentences: list[str] = field(default_factory=list)
    """
    The sentences the engine said, in order.
    """

    unawaited_sentences: list[str] = field(default_factory=list)
    """
    The sentences the caller sent without waiting for them to be said.
    """

    @called_positionally
    def create_client(self, node: Any, action_type: Any, server: str) -> Any:
        """
        :return: A client of the talk request action that hands its goals to this
            engine.
        """
        return SimpleNamespace(
            wait_for_server=lambda timeout_sec: True,
            send_goal=lambda goal: self.said_sentences.append(goal.data.sentence),
            send_goal_async=lambda goal: self.unawaited_sentences.append(
                goal.data.sentence
            ),
            destroy=lambda: None,
        )


@dataclass(kw_only=True)
class VoiceMessage:
    """
    A sentence in a language, shaped like the robot's voice message.
    """

    language: int
    """
    The language the sentence is said in.
    """

    sentence: str
    """
    What is said.
    """

    @classproperty
    def ENGLISH(cls) -> int:
        """
        The language English, as the robot's voice message numbers it.
        """
        return 1


def test_each_sentence_is_said_to_its_end_before_the_next(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """
    Each sentence is handed to the speech engine and waited for, never sent unawaited.
    """
    speech_engine = SentenceAwaitingSpeechEngine()
    monkeypatch.setattr(demo, "find_spec", lambda name: True)
    monkeypatch.setattr(demo, "ActionClient", speech_engine.create_client)
    monkeypatch.setattr(
        demo,
        "get_action",
        lambda interface: SimpleNamespace(Goal=lambda data: SimpleNamespace(data=data)),
    )
    monkeypatch.setattr(demo, "get_message", lambda interface: VoiceMessage)
    monkeypatch.setattr(
        demo.SayWhatIsSeenDemonstration,
        "ros_node",
        SimpleNamespace(get_logger=lambda: SimpleNamespace(info=print, warning=print)),
    )
    sentences = ["I see a cup small on the left.", "I do not see any objects."]
    demonstration = demo.TableDemonstration()
    for sentence in sentences:
        demonstration.say(sentence=sentence)
    assert (speech_engine.said_sentences, speech_engine.unawaited_sentences) == (
        sentences,
        [],
    )


# %% the YOLO weights and the meshes


@pytest.mark.skipif(
    not ModelFile.ULTIMATE_MODEL_V26.exists(),
    reason="The YOLO weights are missing from the models folder",
)
def test_weights_detect_every_textured_object() -> None:
    """
    The YOLO weights detect every textured object.
    """
    class_names = set(YOLO(str(ModelFile.ULTIMATE_MODEL_V26)).names.values())
    assert set(TexturedObject) <= class_names


@pytest.mark.skipif(
    "iai_objects" not in get_packages_with_prefixes(),
    reason="The ROS package iai_objects is installed only on the robot's laptop",
)
@pytest.mark.parametrize("textured_object", list(TexturedObject))
def test_textured_object_has_a_mesh(textured_object: TexturedObject) -> None:
    """
    Every textured object has its mesh installed.
    """
    assert textured_object.mesh_file.is_file()
