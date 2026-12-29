"""
The action that puts down what an arm holds.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray

from cramph.node import StatechartNode
from coraplex.robot_plans.actions.base import SequentialAction
from cramph.composites import Parallel
from cramph.world_access import WorldAccess
from giskardpy.motion_statechart.mixins import HasGoalPoseParameter
from coraplex.robot_plans.mixins import (
    GraspPoseSequence,
    HasArmParameter,
    HasGraspableParameter,
    HasGraspApproach,
    HasPlacingCruiseLinearVelocityParameter,
    HasTransportCruiseLinearVelocityParameter,
    HasMaxReleaseOpeningVelocityParameter,
    HasRetractCruiseLinearVelocityParameter,
    HasVariablePoses,
    MovesToolCenterPoint,
    OperatesGripper,
    ReattachesBranches,
)
from semantic_digital_twin.collision_checking.collision_matrix import CollisionRule
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionForEndEffector,
)
from semantic_digital_twin.datastructures.definitions import GripperState
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.robots.exceptions import MissingMobileBaseError
from semantic_digital_twin.robots.robot_part_mixins import HasMobileBase
from krrood.patterns.field_metadata import JSONMetadata
from krrood_spatial_math.spatial_types import (
    AxisAngle,
    HomogeneousTransformationMatrix3Dimensional,
    Pose3Dimensional,
    RotationMatrix,
    Vector3Dimensional,
)

# %% placing a held object


@dataclass(eq=False, repr=False, kw_only=True)
class PlaceAction(
    MovesToolCenterPoint,
    OperatesGripper,
    ReattachesBranches,
    HasVariablePoses,
    SequentialAction,
    HasArmParameter,
    HasGraspableParameter,
    HasGoalPoseParameter,
    HasGraspApproach,
    HasPlacingCruiseLinearVelocityParameter,
    HasTransportCruiseLinearVelocityParameter,
    HasMaxReleaseOpeningVelocityParameter,
    HasRetractCruiseLinearVelocityParameter,
):
    """
    Puts down :attr:`graspable`, which :attr:`arm` holds, so that it ends up at
    :attr:`goal_pose` however it is held.

    The grasp is measured when the place starts, so the place can be planned before the
    object is picked up.
    """

    _tool_goals: GraspPoseSequence | None = field(
        default=None,
        init=False,
        repr=False,
        metadata=JSONMetadata(serialize=True).as_dict(),
    )
    """
    The tool frame goals releasing the object, set to the release of the grasp measured
    when this place starts.

    Sent along with the place, because a receiver does not expand it again.
    """

    def create_temporary_collision_rules(self) -> list[CollisionRule]:
        """
        :return: An allowance for the gripper of :attr:`arm` to touch the surroundings of
            the object, which it is around from setting it down until it has retracted,
            the moment the object is put back under the world included.
        """
        return [AllowCollisionForEndEffector(end_effector=self.arm.end_effector)]

    def create_steps(self) -> list[StatechartNode]:
        reference_frame = self.goal_pose.reference_frame
        self._tool_goals = GraspPoseSequence(
            pre_grasp=self.create_variable_pose(
                name="pre_grasp", reference_frame=reference_frame
            ),
            grasp=self.create_variable_pose(
                name="grasp", reference_frame=reference_frame
            ),
            retreat=self.create_variable_pose(
                name="retreat", reference_frame=reference_frame
            ),
        )
        # A release runs the grasp backwards: down from above the target, then out
        # along the way the grasp was approached.
        return [
            self.tool_center_point_goal(
                target=self._tool_goals.retreat,
                arm=self.arm,
                cruise_linear_velocity=self.transport_cruise_linear_velocity,
            ),
            self.tool_center_point_goal(
                target=self._tool_goals.grasp,
                arm=self.arm,
                cruise_linear_velocity=self.placing_cruise_linear_velocity,
            ),
            Parallel(
                nodes=[
                    self.gripper_goal_type.create_gripper_goal(
                        configuration=self.arm.end_effector.default_configuration(
                            state_type=GripperState.OPEN,
                            finger_velocity=self.max_release_opening_velocity,
                        )
                    ),
                    # Keeps the gripper in place while it opens, whatever else
                    # moves the robot meanwhile.
                    self.tool_center_point_goal(
                        target=self._tool_goals.grasp, arm=self.arm
                    ),
                ]
            ),
            *self.reattach(branch_root=self.graspable.root, new_parent=self.world.root),
            # The gripper starts out around the object it has just let go of.
            self.tool_center_point_goal(
                target=self._tool_goals.pre_grasp,
                arm=self.arm,
                cruise_linear_velocity=self.retract_cruise_linear_velocity,
            ),
        ]

    @property
    def variable_poses(self) -> list[Pose3Dimensional]:
        """
        Differs from
        :attr:`~coraplex.robot_plans.mixins.HasVariablePoses.variable_poses` in holding
        no pose before this place expanded.
        """
        if self._tool_goals is None:
            return []
        return self._tool_goals.poses

    def compute_world_access(self) -> WorldAccess:
        """
        Differs from :meth:`~cramph.node.StatechartNode.compute_world_access` in also
        reading where :attr:`graspable` is attached, since the grasp it releases is
        measured there when it starts.
        """
        return (
            super()
            .compute_world_access()
            .union_with(other=WorldAccess(read_frames=frozenset({self.graspable.root})))
        )

    def placed_object_pose(self) -> Pose3Dimensional:
        """
        :return: Where :attr:`graspable` is put down, which is :attr:`goal_pose`.
        """
        return self.goal_pose

    def on_start(self) -> None:
        """
        Differs from :meth:`~coraplex.robot_plans.actions.base.Action.on_start` in also
        setting :attr:`_tool_goals` to the release of the grasp :attr:`arm` has on
        :attr:`graspable` now.
        """
        super().on_start()
        end_effector = self.arm.end_effector
        grasp = GraspCandidate(
            graspable=self.graspable,
            grasp_pose=end_effector.body_T_grasp(
                body=self.graspable.root,
                tool_P_grasp=end_effector.tool_P_grasp_when_closed,
            ),
        )
        place_sequence = self.grasp_pose_sequence(
            reference_T_grasp=grasp.moved_to(
                reference_T_object=self.placed_object_pose()
            ),
            end_effector=end_effector,
            grasp_candidate=grasp,
        )
        for variable_pose, pose in zip(self._tool_goals.poses, place_sequence.poses):
            self.set_variable_pose(variable_pose=variable_pose, value=pose)


# %% placing with the gripper pointing forward


@dataclass(eq=False, repr=False, kw_only=True)
class ForwardReachingPlaceAction(PlaceAction):
    """
    Puts down :attr:`graspable` at the position of :attr:`goal_pose`, leaning as the
    goal pose says, but turned so that the gripper points the way the robot's base faces
    when the place starts, unless the gripper would point up or down.

    .. note:: The object does not end up turned the way :attr:`goal_pose` says.
    """

    steepest_slope: float = np.pi / 4
    """
    How far the gripper may point above or below the surface the object is put down on,
    in radians, to still be turned.

    Beyond that, the object is put down turned as it is held.
    """

    def create_steps(self) -> list[StatechartNode]:
        """
        Differs from :meth:`PlaceAction.create_steps` in refusing a robot that faces no
        direction.

        :raises MissingMobileBaseError: If the robot has no mobile base.
        """
        if not isinstance(self.robot, HasMobileBase):
            raise MissingMobileBaseError(robot_part=self.robot)
        return super().create_steps()

    def compute_world_access(self) -> WorldAccess:
        """
        Differs from :meth:`PlaceAction.compute_world_access` in also reading where the
        robot's base stands, since the way it faces is measured when the place starts.
        """
        root_to_base = self.world.compute_chain_of_connections(
            root=self.world.root, tip=self.robot.mobile_base.root
        )
        return (
            super()
            .compute_world_access()
            .union_with(
                other=WorldAccess(
                    read_degrees_of_freedom=frozenset(
                        degree_of_freedom
                        for connection in root_to_base
                        for degree_of_freedom in connection.dofs
                    )
                )
            )
        )

    def placed_object_pose(self) -> Pose3Dimensional:
        """
        Differs from :meth:`PlaceAction.placed_object_pose` in how far the object is
        turned about its upright axis.
        """
        root_T_goal = self.world.transform(
            spatial_object=self.goal_pose, target_frame=self.world.root
        ).to_coordinate_change()
        goal_V_upright = self._upright_axis(root_T_goal=root_T_goal)
        angle = self._angle_to_turn(
            root_T_goal=root_T_goal, goal_V_upright=goal_V_upright
        )
        goal_R_object = RotationMatrix.from_axis_angle(
            axis_angle=AxisAngle(
                axis=Vector3Dimensional.from_iterable(data=goal_V_upright), angle=angle
            )
        )
        return Pose3Dimensional(
            position=root_T_goal.position,
            orientation=(root_T_goal @ goal_R_object).quaternion,
            reference_frame=self.world.root,
        )

    @staticmethod
    def _upright_axis(
        *, root_T_goal: HomogeneousTransformationMatrix3Dimensional
    ) -> NDArray[np.float64]:
        """
        :param root_T_goal: The goal pose in the root of the world.
        :return: The axis of the goal pose that is closest to vertical, which is not its
            z-axis if it lays the object on its side.
        """
        return np.eye(3)[np.argmax(np.abs(root_T_goal.to_np()[2, :3]))]

    def _angle_to_turn(
        self,
        *,
        root_T_goal: HomogeneousTransformationMatrix3Dimensional,
        goal_V_upright: NDArray[np.float64],
    ) -> float:
        """
        :param root_T_goal: The goal pose in the root of the world.
        :param goal_V_upright: The axis of the goal pose the object is turned about.
        :return: How far to turn the object, in radians, for the gripper to point the
            way the base faces, or, if the gripper points too steeply for that, for the
            object to be turned as it is held.
        """
        goal_T_root = root_T_goal.inverse()
        object_V_approach = self.world.transform(
            spatial_object=self.arm.end_effector.approach_axis,
            target_frame=self.graspable.root,
        ).to_np()[:3]
        if abs(goal_V_upright @ object_V_approach) > np.sin(self.steepest_slope):
            goal_T_held = goal_T_root @ self.graspable.root.global_transform
            return self._angle_of_closest_turn(
                axis=goal_V_upright,
                turned=np.eye(3),
                wanted=goal_T_held.to_np()[:3, :3],
            )
        mobile_base = self.robot.mobile_base
        goal_V_front = (
            goal_T_root @ mobile_base.root.global_transform @ mobile_base.forward_axis
        )
        return self._angle_of_closest_turn(
            axis=goal_V_upright,
            turned=object_V_approach[:, None],
            wanted=goal_V_front.to_np()[:3, None],
        )

    @staticmethod
    def _angle_of_closest_turn(
        *,
        axis: NDArray[np.float64],
        turned: NDArray[np.float64],
        wanted: NDArray[np.float64],
    ) -> float:
        """
        :param axis: The axis to turn about, of length one.
        :param turned: The directions that are turned, one per column.
        :param wanted: Where each of them should point, in the same order.
        :return: How far to turn, in radians, for the directions to come closest to where
            they should point.
        """
        sine = axis @ np.cross(turned, wanted, axis=0).sum(axis=1)
        cosine = np.sum(turned * wanted) - (axis @ turned) @ (axis @ wanted)
        return float(np.arctan2(sine, cosine))
