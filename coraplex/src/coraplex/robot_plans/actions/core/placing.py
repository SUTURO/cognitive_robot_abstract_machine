"""
The action that puts down what an arm holds.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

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
from krrood_spatial_math.spatial_types import Pose3Dimensional, RotationMatrix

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
    Puts down :attr:`graspable` at the position of :attr:`goal_pose`, upright as the
    goal pose says, but turned so that the gripper points the way the robot's base faces
    when the place starts, unless the gripper points up or down.
    """

    steepest_slope: float = np.pi / 4
    """
    How far the gripper may point above or below the horizontal, in radians, to still be
    turned.

    Beyond that, the object is put down turned as it is held.
    """

    def placed_object_pose(self) -> Pose3Dimensional:
        """
        Differs from :meth:`PlaceAction.placed_object_pose` in the yaw, which points the
        gripper the way the base faces.

        :raises MissingMobileBaseError: If the robot has no mobile base.
        """
        if not isinstance(self.robot, HasMobileBase):
            raise MissingMobileBaseError(robot_part=self.robot)
        root = self.world.root
        root_T_goal = self.world.transform(
            spatial_object=self.goal_pose, target_frame=root
        )
        roll, pitch, _ = root_T_goal.rotation_matrix.rpy
        upright_R_object = RotationMatrix.from_rpy(roll=roll, pitch=pitch).to_np()
        object_V_approach = self.world.transform(
            spatial_object=self.arm.end_effector.approach_axis,
            target_frame=self.graspable.root,
        ).to_np()
        upright_V_approach = upright_R_object @ object_V_approach
        mobile_base = self.robot.mobile_base
        _, _, heading = (
            mobile_base.root.global_transform.rotation @ mobile_base.base_R_front
        ).rpy
        slope = np.arctan2(
            abs(upright_V_approach[2]), np.hypot(*upright_V_approach[:2])
        )
        if slope <= self.steepest_slope:
            yaw = float(heading) - np.arctan2(
                upright_V_approach[1], upright_V_approach[0]
            )
        else:
            _, _, yaw = self.graspable.root.global_pose.rotation_matrix.rpy
        return Pose3Dimensional.from_xyz_rpy(
            x=root_T_goal.x,
            y=root_T_goal.y,
            z=root_T_goal.z,
            roll=roll,
            pitch=pitch,
            yaw=yaw,
            reference_frame=root,
        )
