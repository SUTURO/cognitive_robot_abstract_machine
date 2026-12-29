"""
Tests of putting down what an arm holds.
"""

from __future__ import annotations

from copy import deepcopy

import numpy as np
import pytest

from krrood.entity_query_language.factories import a
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from coraplex.robot_plans.actions.core.placing import (
    ForwardReachingPlaceAction,
    PlaceAction,
)
from coraplex.robot_plans.actions.core.robot_body import ParkArmsAction
from cramph.composites import Sequence
from cramph.context import ContextExtension
from giskardpy.motion_statechart.tasks.cartesian_tasks import CartesianPose
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.robots.exceptions import MissingMobileBaseError
from semantic_digital_twin.robots.pr2 import PR2
from semantic_digital_twin.robots.robot_parts import Arm
from semantic_digital_twin.robots.tracy import Tracy
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import Milk
from krrood_spatial_math.spatial_types import Pose3Dimensional, Vector3Dimensional
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import FixedConnection
from semantic_digital_twin.world_description.geometry import Box, Scale
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from semantic_digital_twin.world_description.world_entity import Body

from ..plan_running import (
    expand,
    robot_extensions,
    run_plan,
    simulated_executor,
    statechart_of,
)

# %% fixtures

HELD_AT = (0.03, -0.02, 0.05)
"""
Where the held object's origin sits relative to the tool frame, in meters; off-centre,
as a rim grasp would hold it.
"""

HELD_YAW = np.pi / 3
"""
How far the held object is turned about the tool frame's z-axis.
"""


@pytest.fixture
def pr2_holding_milk(simple_pr2_context):
    """
    A PR2 whose left tool frame holds the milk off-centre, at :data:`HELD_AT`, and the
    extensions it acts in.
    """
    world, robot, extensions = simple_pr2_context
    milk_body = world.get_body_by_name(name="milk.stl")
    milk = Milk(root=milk_body)
    tool_frame = robot.left_arm.end_effector.tool_frame
    with world.modify_world():
        world.move_branch(branch_root=milk_body, new_parent=tool_frame)
        world.add_semantic_annotation(semantic_annotation=milk)
    milk_body.parent_connection.origin = (
        HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=HELD_AT[0],
            y=HELD_AT[1],
            z=HELD_AT[2],
            yaw=HELD_YAW,
            reference_frame=tool_frame,
        )
    )
    world.notify_state_change()
    return world, robot, milk, extensions


def _tool_goals_of(place: PlaceAction) -> list[CartesianPose]:
    """
    :return: The tool center point goals the expanded `place` runs, in order.
    """
    return [node for node in place.descendants if isinstance(node, CartesianPose)]


def _start(place: PlaceAction, extensions) -> PlaceAction:
    """
    Compile `place` in a statechart of its own and start it, which measures the grasp
    its goals release.

    :return: `place`, started.
    """
    executor = simulated_executor(extensions)
    executor.compile(statechart=statechart_of(executor, Sequence(nodes=[place])))
    place.on_start()
    return place


def _root_T_placed_object(place: PlaceAction) -> np.ndarray:
    """
    :param place: A started place.
    :return: Where the object is once the gripper is at the goal it releases it at.
    """
    tool_goal = _tool_goals_of(place)[1].goal_pose
    root_T_tool = (
        place.world.compute_forward_kinematics_np(
            root=place.world.root, tip=tool_goal.reference_frame
        )
        @ tool_goal.evaluate()
    )
    tool_T_object = place.world.transform(
        spatial_object=place.graspable.root.global_transform,
        target_frame=place.arm.end_effector.tool_frame,
    )
    return root_T_tool @ tool_T_object.to_np()


# %% releasing what is actually held


def test_a_place_puts_the_held_object_on_the_target_however_it_is_held(
    pr2_holding_milk,
):
    """
    Sending the tool frame to the target pose itself would place the object wherever
    the grasp happens to hold it, which is beside the target unless the object is held
    at its own origin. The release has to account for the transform the gripper
    actually holds it at.
    """
    world, robot, milk, extensions = pr2_holding_milk
    target = Pose3Dimensional.from_xyz_rpy(
        x=1.2, y=0.4, z=0.9, yaw=np.pi / 4, reference_frame=world.root
    )
    place = _start(
        PlaceAction(arm=robot.left_arm, graspable=milk, goal_pose=target),
        extensions,
    )

    np.testing.assert_allclose(
        _root_T_placed_object(place), target.to_coordinate_change().to_np(), atol=1e-9
    )


def _hold_turned(robot: PR2, milk: Milk, *, pitch: float = 0.0) -> None:
    """
    Turn `milk` in the left gripper of `robot` by :data:`HELD_YAW` about the vertical.

    :param pitch: How far the milk is tipped over in that direction; it stands upright
        by default.
    """
    world = robot._world
    tool_frame = robot.left_arm.end_effector.tool_frame
    x, y, z = tool_frame.global_pose.position.to_np()[:3]
    world_T_milk = HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
        x=x,
        y=y,
        z=z,
        pitch=pitch,
        yaw=HELD_YAW,
        reference_frame=world.root,
    )
    milk.root.parent_connection.origin = world.transform(
        spatial_object=world_T_milk, target_frame=tool_frame
    )
    world.notify_state_change()


def _turn_robot(robot: PR2, *, yaw: float) -> None:
    """
    Turn `robot` on the spot so that its base faces `yaw` in the world.
    """
    world = robot._world
    robot.root.parent_connection.origin = (
        HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            yaw=yaw, reference_frame=world.root
        )
    )
    world.notify_state_change()


def test_a_forward_reaching_place_points_the_gripper_the_way_the_robot_faces(
    pr2_holding_milk,
) -> None:
    """
    The object ends at the position of the target and as upright as the target, reached
    by a gripper that points the way the base faces, however the robot is turned and
    whichever frame the target is given in.
    """
    world, robot, milk, extensions = pr2_holding_milk
    heading = np.pi / 3
    _turn_robot(robot, yaw=heading)
    world.get_connection_by_name(name="l_wrist_flex_joint").position = -0.5
    world.notify_state_change()
    _hold_turned(robot, milk)
    target = Pose3Dimensional.from_xyz_rpy(
        x=0.6, y=0.1, z=0.9, yaw=2.0, reference_frame=robot.root
    )
    root_T_target = world.transform(
        spatial_object=target, target_frame=world.root
    ).to_np()
    place = _start(
        ForwardReachingPlaceAction(
            arm=robot.left_arm, graspable=milk, goal_pose=target
        ),
        extensions,
    )

    root_T_milk = _root_T_placed_object(place)
    milk_V_approach = world.transform(
        spatial_object=robot.left_arm.end_effector.approach_axis,
        target_frame=milk.root,
    ).to_np()
    root_V_approach = root_T_milk @ milk_V_approach

    np.testing.assert_allclose(root_T_milk[:3, 3], root_T_target[:3, 3], atol=1e-9)
    np.testing.assert_allclose(root_T_milk[:3, 2], root_T_target[:3, 2], atol=1e-9)
    assert np.arctan2(root_V_approach[1], root_V_approach[0]) == pytest.approx(heading)


@pytest.mark.parametrize(
    ("roll", "upright_axis"),
    [
        pytest.param(0.2, 2, id="on a slope"),
        pytest.param(np.pi / 2, 1, id="on its side"),
    ],
)
def test_a_forward_reaching_place_leans_the_object_the_way_the_target_leans(
    pr2_holding_milk, roll: float, upright_axis: int
) -> None:
    """
    The object is only turned about its axis that points up at the target, so it still
    rests on the side the target puts it on.
    """
    world, robot, milk, extensions = pr2_holding_milk
    _hold_turned(robot, milk)
    target = Pose3Dimensional.from_xyz_rpy(
        x=1.2, y=0.4, z=0.9, roll=roll, yaw=2.0, reference_frame=world.root
    )

    place = _start(
        ForwardReachingPlaceAction(
            arm=robot.left_arm, graspable=milk, goal_pose=target
        ),
        extensions,
    )

    np.testing.assert_allclose(
        _root_T_placed_object(place)[:3, upright_axis],
        target.to_np()[:3, upright_axis],
        atol=1e-9,
    )


@pytest.mark.parametrize(
    ("forearm_roll", "wrist_flex", "steepest_slope"),
    [
        pytest.param(0.0, -1.5, np.pi / 4, id="from below"),
        pytest.param(np.pi, -1.5, np.pi / 4, id="from above"),
        pytest.param(0.0, -1.0, np.pi / 4, id="from steeply below"),
        pytest.param(0.0, -0.5, 0.1, id="beyond a smaller limit"),
    ],
)
def test_a_forward_reaching_place_keeps_the_turn_of_an_object_held_steeply(
    pr2_holding_milk, forearm_roll: float, wrist_flex: float, steepest_slope: float
) -> None:
    """
    A gripper that points up or down faces no side the robot could be aligned with, so
    the object is put down turned the way it is held.
    """
    world, robot, milk, extensions = pr2_holding_milk
    world.get_connection_by_name(name="l_forearm_roll_joint").position = forearm_roll
    world.get_connection_by_name(name="l_wrist_flex_joint").position = wrist_flex
    world.notify_state_change()
    _hold_turned(robot, milk)
    target = Pose3Dimensional.from_xyz_rpy(
        x=1.2, y=0.4, z=0.9, reference_frame=world.root
    )

    place = _start(
        ForwardReachingPlaceAction(
            arm=robot.left_arm,
            graspable=milk,
            goal_pose=target,
            steepest_slope=steepest_slope,
        ),
        extensions,
    )

    expected = Pose3Dimensional.from_xyz_rpy(
        x=1.2, y=0.4, z=0.9, yaw=HELD_YAW, reference_frame=world.root
    )
    np.testing.assert_allclose(
        _root_T_placed_object(place), expected.to_np(), atol=1e-9
    )


@pytest.mark.parametrize(
    "tipped",
    [
        pytest.param(-np.radians(89), id="less than flat"),
        pytest.param(-np.radians(91), id="more than flat"),
    ],
)
def test_a_forward_reaching_place_stands_a_tipped_object_up_the_shortest_way(
    pr2_holding_milk, tipped: float
) -> None:
    """
    An object taken from above lies on its side while the arm is level.

    It is stood up without turning it about the vertical, whichever side of lying flat
    it is on.
    """
    world, robot, milk, extensions = pr2_holding_milk
    _turn_robot(robot, yaw=HELD_YAW)
    _hold_turned(robot, milk, pitch=tipped)
    target = Pose3Dimensional.from_xyz_rpy(
        x=1.2, y=0.4, z=0.9, reference_frame=world.root
    )

    place = _start(
        ForwardReachingPlaceAction(
            arm=robot.left_arm, graspable=milk, goal_pose=target
        ),
        extensions,
    )

    expected = Pose3Dimensional.from_xyz_rpy(
        x=1.2, y=0.4, z=0.9, yaw=HELD_YAW, reference_frame=world.root
    )
    np.testing.assert_allclose(
        _root_T_placed_object(place), expected.to_np(), atol=1e-9
    )


def test_a_forward_reaching_place_measures_the_hold_when_it_starts(
    pr2_holding_milk,
) -> None:
    """
    A place is built before the robot drives to where it starts, and the base turning on
    the way turns an object held from above with it.
    """
    world, robot, milk, extensions = pr2_holding_milk
    world.get_connection_by_name(name="l_forearm_roll_joint").position = np.pi
    world.get_connection_by_name(name="l_wrist_flex_joint").position = -1.5
    world.notify_state_change()
    _hold_turned(robot, milk)
    place = _start(
        ForwardReachingPlaceAction(
            arm=robot.left_arm,
            graspable=milk,
            goal_pose=Pose3Dimensional.from_xyz_rpy(
                x=1.2, y=0.4, z=0.9, reference_frame=world.root
            ),
        ),
        extensions,
    )

    _turn_robot(robot, yaw=np.pi / 2)
    place.on_start()

    expected = Pose3Dimensional.from_xyz_rpy(
        x=1.2, y=0.4, z=0.9, yaw=HELD_YAW + np.pi / 2, reference_frame=world.root
    )
    np.testing.assert_allclose(
        _root_T_placed_object(place), expected.to_np(), atol=1e-9
    )


def test_a_forward_reaching_place_reads_where_the_base_stands(
    pr2_holding_milk: tuple[World, PR2, Milk, list[ContextExtension]],
) -> None:
    """
    The direction the base faces decides how the object is turned, so the drive before
    the place can be the cause of its failure.
    """
    world, robot, milk, extensions = pr2_holding_milk
    place = _start(
        ForwardReachingPlaceAction(
            arm=robot.left_arm,
            graspable=milk,
            goal_pose=Pose3Dimensional(reference_frame=world.root),
        ),
        extensions,
    )

    access = place.compute_world_access()

    drive = robot.root.parent_connection
    assert access.read_degrees_of_freedom >= {drive.x, drive.y, drive.yaw}
    assert access.read_frames == {milk.root}


def test_a_forward_reaching_place_is_refused_for_a_robot_without_a_base(
    tracy_world: World,
) -> None:
    """
    A robot that cannot drive has no direction it faces, which is noticed when the plan
    is built and not once the object is in the hand.
    """
    world = deepcopy(tracy_world)
    tracy = world.get_semantic_annotations_by_type(semantic_annotation_type=Tracy)[0]
    milk = Milk(
        root=Body(
            name=PrefixedName(name="milk"),
            collision=ShapeCollection(shapes=[Box(scale=Scale(x=0.05, y=0.05, z=0.2))]),
        )
    )
    with world.modify_world():
        world.add_connection(
            connection=FixedConnection(
                parent=tracy.left_arm.end_effector.tool_frame, child=milk.root
            )
        )
        world.add_semantic_annotation(semantic_annotation=milk)
    place = ForwardReachingPlaceAction(
        arm=tracy.left_arm,
        graspable=milk,
        goal_pose=Pose3Dimensional(reference_frame=world.root),
    )

    executor = simulated_executor(robot_extensions(tracy))
    plan = Sequence(nodes=[ParkArmsAction(arms=tracy.all_arms), place])

    with pytest.raises(MissingMobileBaseError):
        statechart_of(executor, plan)


def test_a_place_runs_the_grasp_backwards(pr2_holding_milk):
    """
    A release comes down onto the target from where a pick-up would lift the object to,
    and leaves the way a pick-up would approach it.
    """
    world, robot, milk, extensions = pr2_holding_milk
    target = Pose3Dimensional.from_xyz_rpy(
        x=1.2, y=0.4, z=0.9, reference_frame=world.root
    )
    place = _start(
        PlaceAction(arm=robot.left_arm, graspable=milk, goal_pose=target),
        extensions,
    )
    end_effector = robot.left_arm.end_effector
    grasp = GraspCandidate(graspable=milk, grasp_pose=end_effector.held_body_T_grasp)
    poses = place.grasp_pose_sequence(
        reference_T_grasp=grasp.moved_to(reference_T_object=target),
        end_effector=end_effector,
        grasp_candidate=grasp,
    )

    tool_goals = [goal.goal_pose for goal in _tool_goals_of(place)]

    # The grasp pose is commanded twice: to come down onto the target, and to stay there
    # while the gripper opens.
    assert len(tool_goals) == 4
    for expected, actual in zip(
        [poses.retreat, poses.grasp, poses.grasp, poses.pre_grasp], tool_goals
    ):
        np.testing.assert_allclose(expected.to_np(), actual.evaluate(), atol=1e-9)


def test_a_place_leaves_the_object_standing_on_the_target(pr2_holding_milk):
    """
    Run to the end, a place hands the object back to the world, standing where it was
    to be put.
    """
    world, robot, milk, extensions = pr2_holding_milk
    # Beside and below where the milk is held, so the arm can reach it from there.
    target = Pose3Dimensional(
        position=milk.root.global_pose.position + Vector3Dimensional(0.0, 0.05, -0.05),
        orientation=milk.root.global_pose.orientation,
        reference_frame=world.root,
    )
    place = PlaceAction(arm=robot.left_arm, graspable=milk, goal_pose=target)

    run_plan(Sequence(nodes=[place]), extensions)

    assert milk.root.parent_connection.parent is world.root
    # The descent ends within the position threshold of the target.
    np.testing.assert_allclose(
        milk.root.global_pose.position.to_np(),
        target.position.to_np(),
        atol=2 * place.position_threshold,
    )


# %% releasing what has not been picked up yet


def test_a_place_after_an_underspecified_pick_up_joins_the_statechart(
    pr2_apartment_context,
):
    """
    An underspecified pick-up is grounded only once it starts, so while the plan is
    built nothing holds the object and no pick-up says how it will be held.
    """
    world, robot, extensions = pr2_apartment_context
    milk = world.get_semantic_annotations_by_type(semantic_annotation_type=Milk)[0]
    target = Pose3Dimensional.from_xyz_rpy(
        x=1.2, y=0.4, z=0.9, reference_frame=world.root
    )

    pick_up = a(PickUpAction)(
        grasp_candidate=milk.grasp_candidates()[0], arm=robot.left_arm
    )
    place = PlaceAction(arm=robot.left_arm, graspable=milk, goal_pose=target)
    expand(Sequence(nodes=[pick_up, place]), extensions)

    assert _arms_moved_by(place, robot) == {robot.left_arm}


# %% the arm that places


def _arms_moved_by(place: PlaceAction, robot) -> set[Arm]:
    """
    :return: The arms of `robot` whose tool frames the expanded `place` moves.
    """
    moved_tips = {goal.kinematic_chain.tip for goal in _tool_goals_of(place)}
    return {arm for arm in robot.all_arms if arm.end_effector.tool_frame in moved_tips}


def test_place_moves_only_the_arm_it_is_given(pr2_apartment_context):
    """
    Nothing holds the object while the plan is built, so the arm comes from the place
    alone.
    """
    world, robot, extensions = pr2_apartment_context
    milk = world.get_semantic_annotations_by_type(semantic_annotation_type=Milk)[0]
    target = Pose3Dimensional.from_xyz_rpy(
        x=1.2, y=0.4, z=0.9, reference_frame=world.root
    )
    place = PlaceAction(arm=robot.right_arm, graspable=milk, goal_pose=target)
    expand(Sequence(nodes=[place]), extensions)

    assert _arms_moved_by(place, robot) == {robot.right_arm}
