"""
Tests of how grippers aim at, hold and enclose objects.
"""

from __future__ import annotations

import logging
from copy import deepcopy
from dataclasses import dataclass

import numpy as np
import pytest
import trimesh
from typing_extensions import Iterator

from semantic_digital_twin.adapters.urdf import URDFParser
from semantic_digital_twin.datastructures.definitions import GripperState
from semantic_digital_twin.datastructures.joint_state import JointState
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.exceptions import (
    GripperAxesNotPerpendicular,
    MoreThanOneBodyHeld,
    NothingHeld,
)
from semantic_digital_twin.robots.hsrb import HSRB, HSRBJoint
from semantic_digital_twin.robots.pr2 import PR2
from semantic_digital_twin.robots.robot_part_mixins import HasTwoFingers
from semantic_digital_twin.robots.robot_parts import AbstractRobot, Camera, EndEffector
from semantic_digital_twin.robots.tracy import Tracy
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    logger,
    Floor,
    Milk,
)
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from krrood_spatial_math.spatial_types import (
    Point3Dimensional,
    Pose3Dimensional,
    RotationMatrix,
    Vector3Dimensional,
)
from krrood_spatial_math.spatial_types_2_dimensional import Point2Dimensional
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import (
    ActiveConnection1DOF,
    Connection6DoF,
    FixedConnection,
)
from semantic_digital_twin.world_description.geometry import Box, Mesh, Scale
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from semantic_digital_twin.world_description.world_entity import (
    Body,
    KinematicStructureEntity,
)

# %% fixtures

POSITION_TOLERANCE = 0.005
"""
How close two distances have to be, in meters, to count as the same distance here.
"""

HELD_BODY_OFFSET = HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
    x=0.01, y=0.02, z=0.03
)
"""
Where the body a gripper holds sits relative to the tool frame.
"""


@pytest.fixture(scope="module")
def _worlds_of_supported_robots_setup(
    supported_abstract_robots: list[type[AbstractRobot]],
) -> Iterator[list[World]]:
    """
    One world per supported robot, parsed from its description and annotated once for
    the module and only ever copied.

    .. note::
        The list is emptied when the module finishes, since pytest holds it until after
        the check for leaked worlds.
    """
    worlds = []
    for abstract_robot in supported_abstract_robots:
        world = URDFParser.from_file(
            file_path=abstract_robot.get_ros_file_path()
        ).create_world()
        abstract_robot.from_world(world=world)
        worlds.append(world)
    yield worlds
    worlds.clear()


@pytest.fixture
def worlds_of_supported_robots(
    _worlds_of_supported_robots_setup: list[World],
) -> Iterator[list[World]]:
    """
    Copies of the worlds of the supported robots whose annotations are in the symbol
    graph of the test that uses them.

    .. note::
        The list is emptied after the test, since pytest holds the last test's fixtures
        until after the check for leaked worlds.
    """
    copies = [deepcopy(world) for world in _worlds_of_supported_robots_setup]
    yield copies
    copies.clear()


@pytest.fixture
def pr2_gripper(pr2_world_copy) -> EndEffector:
    """
    The left gripper of a PR2, in a world built from the robot's description alone.
    """
    return pr2_world_copy.get_semantic_annotations_by_type(
        semantic_annotation_type=PR2
    )[0].left_arm.end_effector


@pytest.fixture
def graspable_box(pr2_world_copy) -> Milk:
    """
    A box-shaped milk carton within the PR2's reach, offering the default ring of
    grasps.
    """
    body = Body(
        name=PrefixedName(name="graspable_box"),
        collision=ShapeCollection(shapes=[Box(scale=Scale(x=0.1, y=0.1, z=0.2))]),
    )
    annotation = Milk(root=body)
    with pr2_world_copy.modify_world():
        pr2_world_copy.add_connection(
            connection=FixedConnection(
                parent=pr2_world_copy.root,
                child=body,
                parent_T_connection_expression=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    x=0.6, z=0.9
                ),
            )
        )
        pr2_world_copy.add_semantic_annotation(semantic_annotation=annotation)
    return annotation


def hold_body(end_effector: EndEffector, name: str = "held_body") -> Body:
    """
    Attach a body below ``end_effector``'s tool frame, as grasping one does.

    :param end_effector: The gripper that should hold the body.
    :param name: The name of the body it should hold.
    :return: The body it now holds.
    """
    world = end_effector._world
    body = Body(name=PrefixedName(name=name))
    with world.modify_world():
        world.add_connection(
            connection=FixedConnection(
                parent=end_effector.tool_frame,
                child=body,
                parent_T_connection_expression=HELD_BODY_OFFSET,
            )
        )
    return body


# %% the axes a gripper states in its tool frame


@dataclass(eq=False, kw_only=True)
class EndEffectorWithSkewedAxes(EndEffector):
    """
    An end effector whose closing axis is not perpendicular to its approach axis.
    """

    @property
    def approach_axis(self) -> Vector3Dimensional:
        return Vector3Dimensional.X(reference_frame=self.tool_frame)

    @property
    def closing_axis(self) -> Vector3Dimensional:
        return Vector3Dimensional(x=1, y=1, z=0, reference_frame=self.tool_frame)

    def setup_hardware_interfaces(self):
        pass

    def setup_joint_states(self) -> list[JointState]:
        return []

    @classmethod
    def setup_default_configuration_in_world_below_robot_root(
        cls, robot_root: KinematicStructureEntity
    ):
        raise NotImplementedError


def test_the_approach_axis_is_the_grasp_frames_x_axis(pr2_gripper) -> None:
    np.testing.assert_allclose(
        (
            pr2_gripper.tool_R_grasp.to_coordinate_change() @ Vector3Dimensional.X()
        ).to_np()[:3],
        pr2_gripper.approach_axis.to_np()[:3],
        atol=1e-9,
    )


def test_the_closing_axis_is_the_grasp_frames_y_axis(pr2_gripper) -> None:
    np.testing.assert_allclose(
        (
            pr2_gripper.tool_R_grasp.to_coordinate_change() @ Vector3Dimensional.Y()
        ).to_np()[:3],
        pr2_gripper.closing_axis.to_np()[:3],
        atol=1e-9,
    )


def test_the_approach_axis_follows_the_grippers_own_convention(
    pr2_gripper, tracy_world
) -> None:
    """
    A PR2 gripper points along its tool frame's x-axis and Tracy's along its z-axis, so
    the very same grasp frame is approached along a different local axis.
    """
    tracy_gripper = tracy_world.get_semantic_annotations_by_type(
        semantic_annotation_type=Tracy
    )[0].left_arm.end_effector

    np.testing.assert_allclose(
        pr2_gripper.approach_axis.to_np()[:3],
        Vector3Dimensional.X().to_np()[:3],
        atol=1e-9,
    )
    np.testing.assert_allclose(
        tracy_gripper.approach_axis.to_np()[:3],
        Vector3Dimensional.Z().to_np()[:3],
        atol=1e-9,
    )


def test_a_gripper_whose_axes_are_not_perpendicular_is_refused(pr2_gripper) -> None:
    with pytest.raises(GripperAxesNotPerpendicular):
        EndEffectorWithSkewedAxes(
            name=PrefixedName(name="skewed_gripper"),
            root=pr2_gripper.root,
            tool_frame=pr2_gripper.tool_frame,
        )


def test_every_robot_states_its_axes_in_the_frame_they_belong_to(
    worlds_of_supported_robots: list[World],
) -> None:
    """
    A gripper's axes are read in its tool frame and a camera's in its root, for every
    robot there is.
    """
    for world in worlds_of_supported_robots:
        for end_effector in world.get_semantic_annotations_by_type(
            semantic_annotation_type=EndEffector
        ):
            assert end_effector.approach_axis.reference_frame is end_effector.tool_frame
            assert end_effector.closing_axis.reference_frame is end_effector.tool_frame
        for camera in world.get_semantic_annotations_by_type(
            semantic_annotation_type=Camera
        ):
            assert camera.viewing_direction.reference_frame is camera.root


# %% tool frame goals


def test_tool_frame_goal_keeps_the_grasp_position(pr2_gripper, graspable_box) -> None:
    grasp = graspable_box.grasp_candidates()[0].grasp_pose

    goal = pr2_gripper.tool_frame_goal(grasp_pose=grasp)

    np.testing.assert_allclose(goal.to_np()[:3, 3], grasp.to_np()[:3, 3], atol=1e-9)


def test_tool_frame_goal_applies_the_end_effectors_own_orientation(
    pr2_gripper, graspable_box
) -> None:
    """
    Two grippers pointing different ways must be sent different orientations for one
    and the same grasp.
    """
    grasp = graspable_box.grasp_candidates()[0].grasp_pose

    goal = pr2_gripper.tool_frame_goal(grasp_pose=grasp)

    expected = (
        grasp.rotation_matrix.to_coordinate_change()
        @ pr2_gripper.tool_R_grasp.inverse()
    )
    np.testing.assert_allclose(
        goal.rotation_matrix.to_np(), expected.to_np(), atol=1e-9
    )


# %% the body a gripper holds


def test_an_empty_gripper_holds_nothing(pr2_gripper) -> None:
    assert pr2_gripper.held_body is None


def test_the_held_body_is_the_one_below_the_tool_frame(pr2_gripper) -> None:
    body = hold_body(pr2_gripper)

    assert pr2_gripper.held_body is body


def test_a_gripper_with_two_bodies_attached_holds_no_single_one(pr2_gripper) -> None:
    """
    Which of them the grasp is on cannot be answered, so it is not guessed at.
    """
    hold_body(pr2_gripper, name="first_body")
    hold_body(pr2_gripper, name="second_body")

    with pytest.raises(MoreThanOneBodyHeld):
        pr2_gripper.held_body


def test_the_grasp_of_an_empty_gripper_cannot_be_read(pr2_gripper) -> None:
    with pytest.raises(NothingHeld):
        pr2_gripper.held_body_T_grasp


def test_the_held_grasp_is_turned_the_way_the_gripper_faces(pr2_gripper) -> None:
    """
    The grasp is what the tool frame reached, so applying the gripper's own orientation
    to it has to lead back to the way the tool frame points.
    """
    body = hold_body(pr2_gripper)

    body_R_grasp = pr2_gripper.held_body_T_grasp.rotation_matrix

    grasp_R_tool = pr2_gripper.tool_R_grasp.inverse()
    body_T_tool = pr2_gripper._world.transform(
        spatial_object=pr2_gripper.tool_frame.global_transform, target_frame=body
    )
    np.testing.assert_allclose(
        (body_R_grasp.to_coordinate_change() @ grasp_R_tool).to_np(),
        body_T_tool.rotation_matrix.to_np(),
        atol=1e-9,
    )


def test_the_held_grasp_sits_where_the_gripper_holds_the_object(pr2_gripper):
    """
    The grasp is read at the point the gripper holds an object, so it sits at that
    point, shifted by how the body hangs off the tool frame.
    """
    body = hold_body(pr2_gripper)

    np.testing.assert_allclose(
        pr2_gripper.held_body_T_grasp.to_np()[:3, 3],
        pr2_gripper.tool_P_grasp_when_closed.to_np()[:3].ravel()
        - HELD_BODY_OFFSET.to_np()[:3, 3],
        atol=1e-9,
    )
    assert pr2_gripper.held_body_T_grasp.reference_frame is body


def test_the_held_grasp_can_be_read_at_any_point_of_the_gripper(pr2_gripper):
    """
    Read at the tool frame itself, the grasp is only the offset the body hangs at.
    """
    hold_body(pr2_gripper)

    body_T_grasp = pr2_gripper.held_body_T_grasp_at(
        tool_P_point=Point3Dimensional(
            0.0, 0.0, 0.0, reference_frame=pr2_gripper.tool_frame
        )
    )

    np.testing.assert_allclose(
        body_T_grasp.to_np()[:3, 3], -HELD_BODY_OFFSET.to_np()[:3, 3], atol=1e-9
    )


def test_the_grasp_on_a_body_not_below_the_tool_frame_is_read_the_same(pr2_gripper):
    """
    Where contact carries a body, it never hangs off the tool frame, yet the gripper
    holds it all the same.
    """
    world = pr2_gripper._world
    carried = Body(name=PrefixedName(name="carried_body"))
    with world.modify_world():
        world.add_connection(
            connection=FixedConnection(
                parent=world.root,
                child=carried,
                parent_T_connection_expression=world.transform(
                    spatial_object=pr2_gripper.tool_frame.global_transform
                    @ HELD_BODY_OFFSET,
                    target_frame=world.root,
                ),
            )
        )
    held = hold_body(pr2_gripper)
    tool_P_grasp = pr2_gripper.tool_P_grasp_when_closed

    np.testing.assert_allclose(
        pr2_gripper.body_T_grasp(body=carried, tool_P_grasp=tool_P_grasp).to_np(),
        pr2_gripper.body_T_grasp(body=held, tool_P_grasp=tool_P_grasp).to_np(),
        atol=1e-9,
    )
    np.testing.assert_allclose(
        pr2_gripper.body_T_grasp(body=held, tool_P_grasp=tool_P_grasp).to_np(),
        pr2_gripper.held_body_T_grasp.to_np(),
        atol=1e-9,
    )


# %% the bodies a gripper encloses


def add_box_at_the_gripper(
    end_effector: EndEffector,
    connection_type: type[Connection6DoF | FixedConnection] = Connection6DoF,
    forward: float = 0.0,
    sideways: float = 0.0,
    parent: Body | None = None,
) -> Body:
    """
    Put a small box where ``end_effector`` grasps, without attaching it to the gripper.

    :param end_effector: The gripper the box is put at.
    :param connection_type: How the box is connected to its parent.
    :param forward: How far the box is moved from there along the x-axis of the tool
        frame, in meters.
    :param sideways: How far the box is moved from there along the y-axis of the tool
        frame, in meters.
    :param parent: The body the box is connected to; the root of the world when
        ``None``.
    :return: The box.
    """
    world = end_effector._world
    parent = parent or world.root
    box = Body(
        name=PrefixedName(name="box_at_the_gripper"),
        collision=ShapeCollection(shapes=[Box(scale=Scale(x=0.02, y=0.02, z=0.02))]),
    )
    with world.modify_world():
        world.add_connection(
            connection=connection_type.create_with_dofs(
                world=world,
                parent=parent,
                child=box,
                parent_T_connection_expression=world.transform(
                    spatial_object=end_effector.tool_frame.global_transform
                    @ HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                        x=forward, y=sideways
                    ),
                    target_frame=parent,
                ),
            )
        )
    return box


@pytest.mark.parametrize(
    "forward", [0.0, -0.08], ids=["at the fingertips", "at the palm"]
)
def test_a_gripper_encloses_a_loose_body_between_its_fingers(
    pr2_gripper: HasTwoFingers, graspable_box: Milk, forward: float
) -> None:
    """
    The carton in front of the robot is outside the gripper, and the gripper's own
    bodies are no bodies it encloses.
    """
    box = add_box_at_the_gripper(pr2_gripper, forward=forward)

    assert pr2_gripper.enclosed_bodies == [box]


def test_a_gripper_does_not_enclose_a_body_that_is_fixed_to_the_world(
    pr2_gripper: HasTwoFingers,
) -> None:
    """
    The robot may hold the handle of a drawer, which stays where it is when the robot
    drives away.
    """
    add_box_at_the_gripper(pr2_gripper, connection_type=FixedConnection)

    assert pr2_gripper.enclosed_bodies == []


@pytest.mark.parametrize(
    "fraction_of_the_way_to_the_middle",
    [0.0, 1.0],
    ids=["beside the fingertips", "beside the middle"],
)
def test_a_gripper_turned_diagonally_does_not_enclose_what_stands_beside_it(
    pr2_gripper: HasTwoFingers, fraction_of_the_way_to_the_middle: float
) -> None:
    """
    A box around the gripper or its fingertips that is aligned with the world would
    reach past the gripper's sides and take in its neighbour.
    """
    world = pr2_gripper._world
    pr2_gripper._robot.root.parent_connection.origin = (
        HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            yaw=np.pi / 4, reference_frame=world.root
        )
    )
    gripper_box = pr2_gripper.bounding_box_collection_in_frame(
        reference_frame=pr2_gripper.tool_frame
    ).bounding_box()
    add_box_at_the_gripper(
        pr2_gripper,
        forward=fraction_of_the_way_to_the_middle * float(gripper_box.center.x),
        sideways=gripper_box.max_y + 0.02,
    )

    assert pr2_gripper.enclosed_bodies == []


def test_a_gripper_without_geometry_encloses_nothing(
    pr2_gripper: HasTwoFingers,
) -> None:
    """
    There is no box around such a gripper that a body could be in.
    """
    add_box_at_the_gripper(pr2_gripper)
    for body in pr2_gripper.bodies_with_collision:
        body.collision = ShapeCollection(shapes=[])

    assert pr2_gripper.enclosed_bodies == []


def is_floor_free_below(point: Point3Dimensional, *, robot: AbstractRobot) -> bool:
    """
    :param point: A point in the frame of the root of the world.
    :param robot: The robot that is to stand on the floor.
    :return: Whether the robot can stand below the point on a new floor.
    """
    world = robot._world
    with world.modify_world():
        floor = Floor.create_with_new_body_in_world(
            name="floor", world=world, scale=Scale(x=10, y=10, z=0.01)
        )
    return floor.navigable_space(robot=robot, margin=0.0).is_free(
        point=Point2Dimensional(point.x, point.y, reference_frame=world.root)
    )


@pytest.mark.parametrize(
    ("connection_type", "is_free"),
    [(Connection6DoF, True), (FixedConnection, False)],
)
def test_what_a_gripper_encloses_does_not_block_the_floor_for_its_robot(
    pr2_gripper: HasTwoFingers,
    connection_type: type[Connection6DoF | FixedConnection],
    is_free: bool,
) -> None:
    """
    The robot can stand below what it holds, but not below something fixed that its
    gripper only surrounds.
    """
    box = add_box_at_the_gripper(pr2_gripper, connection_type=connection_type)

    assert (
        is_floor_free_below(box.global_pose.position, robot=pr2_gripper._robot)
        == is_free
    )


def test_a_gripper_at_a_building_that_is_free_to_move_does_not_carry_its_floor(
    pr2_gripper: HasTwoFingers,
) -> None:
    """
    Merging a building into the world of a robot connects it by a free connection.
    """
    building = World.create_with_root_body()
    with building.modify_world():
        Floor.create_with_new_body_in_world(
            name="floor", world=building, scale=Scale(x=10, y=10, z=0.01)
        )
    world = pr2_gripper._world
    world.merge_world(other=building)
    [floor] = world.get_semantic_annotations_by_type(semantic_annotation_type=Floor)
    add_box_at_the_gripper(
        pr2_gripper, connection_type=FixedConnection, parent=floor.root
    )

    space = floor.navigable_space(robot=pr2_gripper._robot, margin=0.0)

    assert space.is_free(point=Point2Dimensional(3.0, 3.0, reference_frame=world.root))


# %% a bowl pinched at its rim


@pytest.fixture(
    params=[(PR2, "pr2_world_copy"), (HSRB, "hsr_world_copy")], ids=["pr2", "hsr"]
)
def closed_gripper(request: pytest.FixtureRequest) -> HasTwoFingers:
    """
    A gripper that is closed, once of a PR2 and once of an HSR.
    """
    robot_type, world_fixture = request.param
    world = request.getfixturevalue(world_fixture)
    [robot] = world.get_semantic_annotations_by_type(
        semantic_annotation_type=robot_type
    )
    gripper = robot.all_end_effectors[0]
    gripper.get_joint_state_by_type(state_type=GripperState.CLOSE).apply_to(world=world)
    return gripper


def add_bowl_at_the_gripper(
    gripper: HasTwoFingers, *, outer_radius: float = 0.075, distance: float = 0.0
) -> Body:
    """
    Put a bowl where ``gripper`` pinches its wall from above, without attaching it to
    the gripper.

    :param gripper: The gripper the bowl is put at.
    :param outer_radius: The radius of the outside of the wall, in meters.
    :param distance: How far the whole bowl is moved away from the fingers from there,
        across its wall, in meters.
    :return: The bowl.
    """
    world = gripper._world
    wall_thickness, height = 0.004, 0.06
    wall = trimesh.creation.annulus(
        r_min=outer_radius - wall_thickness, r_max=outer_radius, height=height
    )
    bowl = Body(name=PrefixedName(name="bowl"))
    bowl.collision = ShapeCollection(
        shapes=[
            Mesh.from_trimesh(
                mesh=wall,
                origin=HomogeneousTransformationMatrix3Dimensional(
                    reference_frame=bowl
                ),
            )
        ],
        reference_frame=bowl,
    )
    bowl_T_pinch = Pose3Dimensional(
        position=Point3Dimensional(
            outer_radius - wall_thickness / 2, 0.0, height / 2 - 0.01
        ),
        orientation=RotationMatrix.from_vectors(
            x=Vector3Dimensional.NEGATIVE_Z(), y=Vector3Dimensional.X()
        ).quaternion,
        reference_frame=bowl,
    )
    with world.modify_world():
        world.add_connection(
            connection=Connection6DoF.create_with_dofs(
                world=world, parent=world.root, child=bowl
            )
        )
    bowl_T_tool = gripper.tool_frame_goal_for_grasp(grasp_pose=bowl_T_pinch)
    bowl.parent_connection.origin = (
        gripper.tool_frame.global_transform
        @ bowl_T_tool.to_coordinate_change().inverse()
        @ HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(x=-distance)
    )
    return bowl


def test_a_gripper_encloses_a_bowl_it_pinches_at_the_rim(
    closed_gripper: HasTwoFingers,
) -> None:
    """
    Only the wall is between the fingers, the centre of the bowl is outside the gripper.
    """
    bowl = add_bowl_at_the_gripper(closed_gripper)

    assert closed_gripper.enclosed_bodies == [bowl]


@pytest.mark.parametrize(
    ("outer_radius", "distance"),
    [(0.075, 0.055), (0.5, -0.3)],
    ids=["beside the bowl", "inside a large bowl"],
)
def test_a_gripper_does_not_enclose_a_bowl_whose_wall_is_not_between_its_fingers(
    closed_gripper: HasTwoFingers, outer_radius: float, distance: float
) -> None:
    """
    The bowl is as close as the pinched one, or its bounding box is around the fingers.
    """
    add_bowl_at_the_gripper(
        closed_gripper, outer_radius=outer_radius, distance=distance
    )

    assert closed_gripper.enclosed_bodies == []


# %% an object of several bodies


def test_a_gripper_that_holds_a_part_encloses_the_whole_object(
    closed_gripper: HasTwoFingers,
) -> None:
    """
    A cup held at its handle has no shape of its own between the fingers, since the
    handle is a body fixed to it.
    """
    whole = add_box_at_the_gripper(closed_gripper, forward=0.5)
    part = add_box_at_the_gripper(
        closed_gripper, connection_type=FixedConnection, parent=whole
    )

    assert set(closed_gripper.enclosed_bodies) == {whole, part}


def test_a_gripper_does_not_enclose_what_the_object_it_holds_stands_on(
    closed_gripper: HasTwoFingers,
) -> None:
    """
    An object can be taken off a tray that is free to move itself.
    """
    tray = add_box_at_the_gripper(closed_gripper, forward=0.5)
    item = add_box_at_the_gripper(closed_gripper, parent=tray)

    assert closed_gripper.enclosed_bodies == [item]


@pytest.fixture
def touched_table(closed_gripper: HasTwoFingers) -> Body:
    """
    A loose table that stands on its leg 0.8 m in front of the fingers, which are around
    the edge of its top.
    """
    world = closed_gripper._world
    position = closed_gripper.tool_frame.global_pose.position
    height = float(position.z)
    table = Body(
        name=PrefixedName(name="table"),
        collision=ShapeCollection(
            shapes=[
                Box(scale=Scale(x=2.0, y=2.0, z=0.01)),
                Box(
                    origin=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                        z=-height / 2
                    ),
                    scale=Scale(x=0.1, y=0.1, z=height),
                ),
            ]
        ),
    )
    with world.modify_world():
        world.add_connection(
            connection=Connection6DoF.create_with_dofs(
                world=world,
                parent=world.root,
                child=table,
                parent_T_connection_expression=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    x=position.x + 0.8, y=position.y, z=height
                ),
            )
        )
    return table


def test_loose_furniture_the_fingers_touch_blocks_the_floor_for_the_robot(
    closed_gripper: HasTwoFingers, touched_table: Body
) -> None:
    """
    The robot does not carry the table.
    """
    position = closed_gripper.tool_frame.global_pose.position

    assert closed_gripper.enclosed_bodies == [touched_table]
    assert not is_floor_free_below(
        Point3Dimensional(position.x + 0.4, position.y, position.z),
        robot=closed_gripper._robot,
    )


def test_loose_furniture_the_fingers_touch_blocks_a_floor_without_a_shape(
    closed_gripper: HasTwoFingers, touched_table: Body
) -> None:
    """
    Such a floor does not tell what stands on it. The box is there because no place
    counts as free in a world without any obstacle.
    """
    world, robot = closed_gripper._world, closed_gripper._robot
    add_box_at_the_gripper(closed_gripper, forward=3.0, connection_type=FixedConnection)
    with world.modify_world():
        floor = Floor.create_with_new_body_in_world(
            name="floor", world=world, scale=Scale(x=10, y=10, z=0.01)
        )
    floor.navigable_space(robot=robot, margin=0.0)
    floor.root.collision = ShapeCollection(shapes=[], reference_frame=floor.root)

    space = floor.navigable_space(robot=robot, margin=0.0)

    table = touched_table.global_pose.position
    assert not space.is_free(
        point=Point2Dimensional(table.x, table.y, reference_frame=world.root)
    )


def test_a_floor_without_a_shape_is_logged(
    closed_gripper: HasTwoFingers, caplog: pytest.LogCaptureFixture
) -> None:
    """
    What the robot carries counts as an obstacle then, which would be hard to notice.
    """
    world = closed_gripper._world
    with world.modify_world():
        floor = Floor.create_with_new_body_in_world(
            name="floor", world=world, scale=Scale(x=10, y=10, z=0.01)
        )
    floor.navigable_space(robot=closed_gripper._robot, margin=0.0)
    floor.root.collision = ShapeCollection(shapes=[], reference_frame=floor.root)

    with caplog.at_level(logging.WARNING, logger=logger.name):
        floor.navigable_space(robot=closed_gripper._robot, margin=0.0)

    assert [record.args for record in caplog.records] == [(str(floor.root.name),)]


def test_loose_furniture_the_fingers_touch_blocks_the_floor_beside_the_one_it_stands_on(
    closed_gripper: HasTwoFingers, touched_table: Body
) -> None:
    """
    The table stands on the floor of the next room, and its top reaches into this one.
    """
    world = closed_gripper._world
    table = touched_table.global_pose.position
    length, border = 10.0, float(table.x) - 0.3
    with world.modify_world():
        floor, _ = (
            Floor.create_with_new_body_in_world(
                name=name,
                world=world,
                scale=Scale(x=length, y=length, z=0.01),
                world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    x=center
                ),
            )
            for name, center in (
                ("floor", border - length / 2),
                ("floor_of_the_next_room", border + length / 2),
            )
        )

    space = floor.navigable_space(robot=closed_gripper._robot, margin=0.0)

    assert not space.is_free(
        point=Point2Dimensional(table.x - 0.6, table.y, reference_frame=world.root)
    )


# %% where a two-finger gripper's fingers meet


def test_the_fingertips_are_the_tips_of_the_two_fingers(pr2_gripper):
    assert pr2_gripper.fingertips.both == (
        pr2_gripper.thumb.tip,
        pr2_gripper.finger.tip,
    )


def test_the_grasp_point_lies_midway_between_the_fingertips(pr2_gripper):
    thumb_tip, finger_tip = (
        pr2_gripper.fingertips._bounding_box(tip=fingertip).center.to_np()[:3].ravel()
        for fingertip in pr2_gripper.fingertips.both
    )

    np.testing.assert_allclose(
        pr2_gripper.fingertips.tool_P_grasp.to_np()[:3].ravel(),
        (thumb_tip + finger_tip) / 2,
        atol=1e-9,
    )


def test_the_grasp_point_is_read_in_the_frame_it_belongs_to(pr2_gripper):
    assert pr2_gripper.fingertips.tool_P_grasp.reference_frame is pr2_gripper.tool_frame


def test_every_two_finger_gripper_can_measure_where_its_fingers_meet(
    worlds_of_supported_robots: list[World],
):
    """
    The measurements are read off the robot's own description, so every two-finger
    gripper there is answers them rather than only the one they were written against.
    """
    for world in worlds_of_supported_robots:
        for gripper in world.get_semantic_annotations_by_type(
            semantic_annotation_type=EndEffector
        ):
            if not isinstance(gripper, HasTwoFingers):
                continue
            assert gripper.fingertips.tool_P_grasp.reference_frame is gripper.tool_frame
            assert (
                gripper.fingertips.thumb_P_facing_point.reference_frame
                is gripper.fingertips.thumb
            )


# %% aiming the fingers rather than the tool frame


def test_the_tool_frame_goal_for_a_grasp_puts_the_grasp_point_on_it(
    pr2_gripper, graspable_box
):
    """
    Reaching the returned pose with the tool frame leaves the point where the fingers
    meet on the grasp frame, which is what the plain tool frame goal does not do.
    """
    grasp = graspable_box.grasp_candidates()[0].grasp_pose

    goal = pr2_gripper.tool_frame_goal_for_grasp(grasp_pose=grasp)

    reached = goal.to_coordinate_change().to_np()
    grasp_point_once_reached = (
        reached[:3, :3] @ pr2_gripper.fingertips.tool_P_grasp.to_np()[:3].ravel()
        + reached[:3, 3]
    )
    np.testing.assert_allclose(
        grasp_point_once_reached, grasp.position.to_np()[:3].ravel(), atol=1e-9
    )


def test_the_goal_for_a_grasp_turns_the_gripper_the_same_way_as_the_tool_frame_goal(
    pr2_gripper, graspable_box
):
    grasp = graspable_box.grasp_candidates()[0].grasp_pose

    np.testing.assert_allclose(
        pr2_gripper.tool_frame_goal_for_grasp(grasp_pose=grasp).rotation_matrix.to_np(),
        pr2_gripper.tool_frame_goal(grasp_pose=grasp).rotation_matrix.to_np(),
        atol=1e-9,
    )


# %% how wide the fingers stand


def test_the_finger_to_thumb_axis_points_from_the_finger_to_the_thumb(
    pr2_gripper,
) -> None:
    fingertips = pr2_gripper.fingertips
    thumb, finger = (
        fingertips._bounding_box(tip=tip).center.vector3.dot(
            other=fingertips.tool_V_finger_to_thumb
        )
        for tip in fingertips.both
    )

    assert thumb > finger


def test_each_facing_point_is_read_in_its_own_tips_frame(pr2_gripper) -> None:
    fingertips = pr2_gripper.fingertips

    assert fingertips.thumb_P_facing_point.reference_frame is fingertips.thumb
    assert fingertips.finger_P_facing_point.reference_frame is fingertips.finger


def test_opening_the_gripper_moves_the_facing_points_apart(pr2_gripper) -> None:
    world = pr2_gripper._world
    with world.reset_state_context():
        pr2_gripper.get_joint_state_by_type(state_type=GripperState.CLOSE).apply_to(
            world=world
        )
        closed = pr2_gripper.fingertips.separation
        pr2_gripper.get_joint_state_by_type(state_type=GripperState.OPEN).apply_to(
            world=world
        )
        opened = pr2_gripper.fingertips.separation

    assert opened > closed


# %% reading where the fingers meet for a state the world does not stand in


def test_the_meeting_point_can_be_read_for_another_state_and_the_world_stands_back_up(
    pr2_gripper,
):
    """
    Standing the gripper in a state inside a reset context is how a state the world
    does not hold is read, and the positions it held come back afterwards.
    """
    world = pr2_gripper._world
    positions_before = world.state.positions.copy()
    as_it_stands = pr2_gripper.fingertips.tool_P_grasp

    with world.reset_state_context():
        pr2_gripper.get_joint_state_by_type(state_type=GripperState.OPEN).apply_to(
            world=world
        )
        while_open = pr2_gripper.fingertips.tool_P_grasp

    np.testing.assert_array_equal(world.state.positions, positions_before)
    assert not np.allclose(while_open.to_np(), as_it_stands.to_np())
    np.testing.assert_allclose(
        pr2_gripper.fingertips.tool_P_grasp.to_np(), as_it_stands.to_np(), atol=1e-9
    )


# %% how far closing carries the point the fingers meet at


def test_swinging_fingers_carry_the_point_they_meet_at_further_out(pr2_gripper):
    """
    A PR2's jaws swing on a linkage rather than sliding, so the point they meet at
    travels along the approach axis as they close.
    """
    assert pr2_gripper.travel_when_closing > POSITION_TOLERANCE


def test_the_travel_is_read_between_the_grippers_own_open_and_closed_states(
    pr2_gripper,
):
    """
    It is the distance the meeting point covers over the gripper's whole range, which
    is what a grasp aimed while the gripper is open has to correct for.
    """
    world = pr2_gripper._world
    with world.reset_state_context():
        reached = []
        for state_type in (GripperState.OPEN, GripperState.CLOSE):
            pr2_gripper.get_joint_state_by_type(state_type=state_type).apply_to(
                world=world
            )
            reached.append(pr2_gripper.fingertips.tool_P_grasp)
    open_P_grasp, closed_P_grasp = reached
    expected = (closed_P_grasp - open_P_grasp).dot(other=pr2_gripper.approach_axis)

    assert pr2_gripper.travel_when_closing == pytest.approx(float(expected))


def test_reading_the_travel_stands_the_world_back_up(tracy_world):
    """
    Reading the travel puts the gripper through its own open and closed states, and the
    positions the world held come back afterwards. The state version moves, since a
    reset context announces that it put the state back.
    """
    gripper = tracy_world.get_semantic_annotations_by_type(
        semantic_annotation_type=Tracy
    )[0].left_arm.end_effector
    positions_before = tracy_world.state.positions.copy()

    gripper.travel_when_closing

    np.testing.assert_array_equal(tracy_world.state.positions, positions_before)


# %% how wide a gripper opens


def test_a_gripper_opens_as_wide_as_its_fingertips_stand_in_its_open_state(
    pr2_gripper,
) -> None:
    world = pr2_gripper._world
    pr2_gripper.get_joint_state_by_type(state_type=GripperState.CLOSE).apply_to(
        world=world
    )
    positions_before = world.state.positions.copy()
    with world.reset_state_context():
        pr2_gripper.get_joint_state_by_type(state_type=GripperState.OPEN).apply_to(
            world=world
        )
        expected = pr2_gripper.fingertips.separation

    assert pr2_gripper.separation_when_open == pytest.approx(expected)
    np.testing.assert_array_equal(world.state.positions, positions_before)


def test_the_separation_expression_follows_the_fingers_as_they_move(
    pr2_gripper,
) -> None:
    """
    One expression of the separation, built once, reads how wide the fingertips stand
    in whichever state the gripper is moved to afterwards.
    """
    world = pr2_gripper._world
    separation = pr2_gripper.fingertips.separation_expression
    readings = {}
    with world.reset_state_context():
        for state_type in (GripperState.OPEN, GripperState.CLOSE):
            pr2_gripper.get_joint_state_by_type(state_type=state_type).apply_to(
                world=world
            )
            readings[state_type] = float(separation.evaluate().item())

    assert readings == {
        GripperState.OPEN: pytest.approx(
            pr2_gripper.separation_in(state_type=GripperState.OPEN)
        ),
        GripperState.CLOSE: pytest.approx(
            pr2_gripper.separation_in(state_type=GripperState.CLOSE)
        ),
    }


def test_a_gripper_stands_as_wide_in_a_state_as_its_fingertips_do_there(
    pr2_gripper,
) -> None:
    world = pr2_gripper._world
    positions_before = world.state.positions.copy()
    with world.reset_state_context():
        pr2_gripper.get_joint_state_by_type(state_type=GripperState.CLOSE).apply_to(
            world=world
        )
        expected = pr2_gripper.fingertips.separation

    assert pr2_gripper.separation_in(state_type=GripperState.CLOSE) == pytest.approx(
        expected
    )
    np.testing.assert_array_equal(world.state.positions, positions_before)


def test_the_finger_connections_are_those_the_grippers_states_drive(
    pr2_gripper,
) -> None:
    driven = [
        connection
        for state_type in (GripperState.OPEN, GripperState.CLOSE)
        for connection in pr2_gripper.get_joint_state_by_type(
            state_type=state_type
        ).connections
    ]

    assert set(pr2_gripper.finger_connections) == set(driven)
    assert len(pr2_gripper.finger_connections) == len(set(driven))


def test_every_two_finger_gripper_drives_every_joint_up_to_its_fingertips(
    worlds_of_supported_robots: list[World],
) -> None:
    """
    A gripper's states decide alone where its fingertips stand, for every robot there
    is, so a goal on the fingertips moves only joints the gripper's states drive.
    """
    for world in worlds_of_supported_robots:
        for gripper in world.get_semantic_annotations_by_type(
            semantic_annotation_type=EndEffector
        ):
            if not isinstance(gripper, HasTwoFingers):
                continue
            driven = {connection.raw_dof for connection in gripper.finger_connections}
            undriven = [
                connection.name
                for tip in gripper.fingertips.both
                for connection in world.compute_chain_of_connections(
                    root=gripper.root, tip=tip
                )
                if isinstance(connection, ActiveConnection1DOF)
                and connection.raw_dof not in driven
            ]
            assert undriven == [], gripper.name


def test_an_hsr_opens_with_its_motor_and_springs_at_their_upper_limits(
    hsr_world_copy,
) -> None:
    [hsr] = hsr_world_copy.get_semantic_annotations_by_type(
        semantic_annotation_type=HSRB
    )
    gripper = hsr.all_arms[0].end_effector
    open_state = gripper.get_joint_state_by_type(state_type=GripperState.OPEN)
    connections = [
        hsr_world_copy.get_connection_by_name(name=joint)
        for joint in (
            HSRBJoint.HAND_MOTOR,
            HSRBJoint.HAND_LEFT_SPRING_PROXIMAL,
            HSRBJoint.HAND_RIGHT_SPRING_PROXIMAL,
        )
    ]

    assert dict(open_state.items()) == {
        connection: connection.raw_dof.limits.upper.position
        for connection in connections
    }


def test_every_two_finger_gripper_stands_narrower_closed_than_open(
    worlds_of_supported_robots: list[World],
) -> None:
    """
    A gripper's closed state brings its fingertips closer together than its open state,
    for every robot there is.
    """
    for world in worlds_of_supported_robots:
        for gripper in world.get_semantic_annotations_by_type(
            semantic_annotation_type=EndEffector
        ):
            if not isinstance(gripper, HasTwoFingers):
                continue
            separations = {}
            with world.reset_state_context():
                for state_type in (GripperState.OPEN, GripperState.CLOSE):
                    gripper.get_joint_state_by_type(state_type=state_type).apply_to(
                        world=world
                    )
                    separations[state_type] = gripper.fingertips.separation
            assert separations[GripperState.CLOSE] < separations[GripperState.OPEN], (
                gripper.name
            )


def test_a_robotiq_2f_85_opens_as_wide_as_its_name_says(tracy_world) -> None:
    """
    The 2F-85 is named for the 85 mm its pads stand apart when open, so this is read on
    the pads' surfaces rather than on the fingertip frames.
    """
    gripper = tracy_world.get_semantic_annotations_by_type(
        semantic_annotation_type=Tracy
    )[0].left_arm.end_effector

    assert gripper.separation_when_open == pytest.approx(0.085, abs=0.001)
