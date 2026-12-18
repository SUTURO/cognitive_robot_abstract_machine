"""
Tasks moving the base a drive carries along the floor and about the vertical, relative
to the parent of that drive, and the nodes putting the base of a robot at a pose.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field

from typing_extensions import Any, Self

import krrood.symbolic_math.symbolic_math as sm
from cramph.composites import Parallel, Sequence
from cramph.node import (
    CompositeNode,
    FailsOnObservingFalse,
    NodeArtifacts,
    StatechartNode,
    SucceedsOnObservingTrue,
    expanded_child_field,
)
from giskardpy.motion_statechart.forward_kinematics_binding import (
    ForwardKinematicsBinding,
)
from giskardpy.motion_statechart.exceptions import RobotWithoutMobileBaseError
from giskardpy.motion_statechart.graph_node import (
    BindsGoalReferenceFrame,
    ConvergingTask,
    MotionNodeArtifacts,
    Task,
)
from giskardpy.motion_statechart.mixins import (
    HasCruiseAngularVelocityParameter,
    HasCruiseVelocityParameter,
    HasGoalPoseParameter,
    HasThresholdParameter,
    HasWeightParameter,
)
from giskardpy.motion_statechart.weights import DefaultWeights, VelocityScale
from krrood.symbolic_math.symbolic_math import Scalar, trinary_if_cases
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Point3,
    Pose,
    RotationMatrix,
    Vector3,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.robots.robot_part_mixins import HasMobileBase
from semantic_digital_twin.robots.robot_parts import AbstractRobot, MobileBase
from semantic_digital_twin.world_description.connections import (
    DifferentialDrive,
    WheeledDrive,
)
from semantic_digital_twin.world_description.world_entity import (
    KinematicStructureEntity,
)
from semantic_digital_twin.world_description.kinematic_chain import KinematicChain

# %% moving a driven base


@dataclass(eq=False, repr=False, kw_only=True)
class DrivenBaseTask(ConvergingTask, HasGoalPoseParameter, ABC):
    """
    Moves the base a drive carries towards :attr:`goal_pose`, relative to the parent of
    the drive as it is whenever the task is built.

    A base moved under another parent while the statechart runs is therefore driven
    relative to that parent, and the joints above the drive are never moved for it.
    """

    driven_body: KinematicStructureEntity
    """
    The body the drive carries.
    """

    parent_T_goal_reference_frame: HomogeneousTransformationMatrix
    """
    The pose of the reference frame of :attr:`goal_pose` relative to the parent of the
    drive, as the goal running this task fixed it.
    """

    @property
    def drive_parent(self) -> KinematicStructureEntity:
        """
        :return: The body the drive carrying :attr:`driven_body` is attached to now.
        """
        return self.driven_body.parent_kinematic_structure_entity

    @property
    def parent_T_goal(self) -> Pose:
        """
        :return: :attr:`goal_pose` relative to :attr:`drive_parent`.
        """
        parent_T_goal = self.parent_T_goal_reference_frame @ self.goal_pose
        parent_T_goal.reference_frame = self.drive_parent
        return parent_T_goal

    def parent_T_base(self) -> HomogeneousTransformationMatrix:
        """
        :return: The pose of :attr:`driven_body` relative to :attr:`drive_parent`, over
            the degrees of freedom of the drive.
        """
        return self.context.world.compose_forward_kinematics_expression(
            self.drive_parent, self.driven_body
        )


@dataclass(eq=False, repr=False, kw_only=True)
class DrivenBaseTaskFromStart(DrivenBaseTask, ABC):
    """
    A task described against the pose the base has when the task starts.
    """

    _parent_T_start_binding: ForwardKinematicsBinding = field(init=False, repr=False)
    """
    Fixes the pose of the base relative to the drive's parent when the task starts.
    """

    def set_up(self) -> None:
        """
        Bind the pose of the base, which the task is described against.
        """
        super().set_up()
        self._parent_T_start_binding = ForwardKinematicsBinding(
            name=PrefixedName("parent_T_start", str(self.name)),
            kinematic_chain=KinematicChain(
                root=self.drive_parent, tip=self.driven_body
            ),
            float_variable_data=self.context.float_variable_data,
        )
        self._parent_T_start_binding.bind(world=self.context.world)

    def on_start(self) -> None:
        """
        Read where the base stands again, so a task that starts anew measures from
        there.
        """
        self._parent_T_start_binding.bind(world=self.context.world)

    @property
    def parent_P_start(self) -> Point3:
        """
        :return: Where the base stood when the task started, relative to the drive's
            parent, expressed relative to the drive's new parent if the drive was moved
            under another parent.
        """
        if self._parent_T_start_binding.kinematic_chain.root is not self.drive_parent:
            self._parent_T_start_binding.change_root(
                root=self.drive_parent, world=self.context.world
            )
        return self._parent_T_start_binding.root_T_tip.position


@dataclass(eq=False, repr=False, kw_only=True)
class BasePosition(DrivenBaseTask, HasCruiseVelocityParameter):
    """
    Drives the base along the floor to below the position of :attr:`goal_pose`, with an
    error in meters.
    """

    def build_artifacts(self) -> MotionNodeArtifacts:
        """
        :return: The artifacts of this task, whose error is the distance along the floor
            between the base and the goal position.
        """
        artifacts = MotionNodeArtifacts()
        parent_P_goal = self.parent_T_goal.position
        parent_P_base = self.parent_T_base().position
        for base_coordinate, goal_coordinate in [
            (parent_P_base.x, parent_P_goal.x),
            (parent_P_base.y, parent_P_goal.y),
        ]:
            artifacts.geometry.add_position_constraint(
                expression_current=base_coordinate,
                expression_goal=goal_coordinate,
                cruise_velocity=self.cruise_velocity,
                velocity_scale=VelocityScale.TRANSLATION,
                quadratic_weight=self.weight,
            )
        parent_V_base_to_goal = parent_P_goal - parent_P_base
        parent_V_base_to_goal.z = 0
        artifacts.error = parent_V_base_to_goal.norm()
        return artifacts


@dataclass(eq=False, repr=False, kw_only=True)
class DrivenBaseRotation(DrivenBaseTask, HasCruiseAngularVelocityParameter, ABC):
    """
    Turns the base about the vertical until it faces the way the orientation
    :meth:`parent_R_goal` describes does, with an error in radians.
    """

    @abstractmethod
    def parent_R_goal(
        self, *, parent_T_base: HomogeneousTransformationMatrix
    ) -> RotationMatrix:
        """
        :param parent_T_base: The pose of the base relative to the drive's parent.
        :return: The orientation the base should have, relative to the drive's parent.
        """

    def build_artifacts(self) -> MotionNodeArtifacts:
        """
        :return: The artifacts of this task, whose error is the angle about the vertical
            between the orientation of the base and the goal orientation.
        """
        artifacts = MotionNodeArtifacts()
        parent_T_base = self.parent_T_base()
        parent_R_base = parent_T_base.rotation_matrix
        parent_R_goal = self.parent_R_goal(parent_T_base=parent_T_base)
        artifacts.geometry.add_yaw_goal_constraint(
            frame_R_current=parent_R_base,
            frame_R_goal=parent_R_goal,
            cruise_velocity=self.cruise_angular_velocity,
            quadratic_weight=self.weight,
        )
        yaw_error = sm.shortest_angular_distance(
            parent_R_base.rpy[2], parent_R_goal.rpy[2]
        )
        artifacts.error = sm.abs(yaw_error)
        return artifacts


@dataclass(eq=False, repr=False, kw_only=True)
class BaseOrientation(DrivenBaseRotation):
    """
    Turns the base to the orientation of :attr:`goal_pose`.
    """

    def parent_R_goal(
        self, *, parent_T_base: HomogeneousTransformationMatrix
    ) -> RotationMatrix:
        return self.parent_T_goal.rotation_matrix


@dataclass(eq=False, repr=False, kw_only=True)
class BaseHeading(DrivenBaseRotation):
    """
    Turns the front of the base towards the position of :attr:`goal_pose`, from wherever
    the base is.
    """

    def parent_R_goal(
        self, *, parent_T_base: HomogeneousTransformationMatrix
    ) -> RotationMatrix:
        parent_V_base_to_goal = self.parent_T_goal.position - self.parent_P_viewpoint(
            parent_T_base=parent_T_base
        )
        parent_V_base_to_goal.scale(1)
        return RotationMatrix.from_vectors(
            x=parent_V_base_to_goal,
            z=Vector3.Z(reference_frame=self.drive_parent),
            reference_frame=self.drive_parent,
        )

    def parent_P_viewpoint(
        self, *, parent_T_base: HomogeneousTransformationMatrix
    ) -> Point3:
        """
        :param parent_T_base: The pose of the base relative to the drive's parent.
        :return: The point relative to the drive's parent the base faces the position of
            :attr:`goal_pose` from.
        """
        return parent_T_base.position


@dataclass(eq=False, repr=False, kw_only=True)
class BaseTurnTowardsGoalPosition(DrivenBaseTaskFromStart, BaseHeading):
    """
    Turns the front of the base towards the position of :attr:`goal_pose`, as seen from
    where the base stood when the task started, so that driving does not bring the base
    closer to facing it.
    """

    def parent_P_viewpoint(
        self, *, parent_T_base: HomogeneousTransformationMatrix
    ) -> Point3:
        """
        Differs from :meth:`BaseHeading.parent_P_viewpoint` in looking from where the
        base stood when this task started.
        """
        return self.parent_P_start


@dataclass(eq=False, repr=False, kw_only=True)
class BaseStraightLinePosition(DrivenBaseTaskFromStart, BasePosition):
    """
    Drives the base to below the position of :attr:`goal_pose` along the straight line
    from where it stood when the task started, and back onto that line whenever it
    strays.
    """

    def build_artifacts(self) -> MotionNodeArtifacts:
        """
        :return: The artifacts of this task, whose error is the distance along the floor
            between the base and the goal position.
        """
        artifacts = MotionNodeArtifacts()
        parent_P_start = self.parent_P_start
        parent_P_goal = self.parent_T_goal.position
        parent_P_base = self.parent_T_base().position
        parent_V_line = parent_P_goal - parent_P_start
        parent_V_line.z = 0
        # scale normalizes in place, so the length has to be read before it
        line_length = parent_V_line.norm()
        parent_V_line.scale(1)
        parent_R_line = RotationMatrix.from_vectors(
            x=parent_V_line,
            z=Vector3.Z(reference_frame=self.drive_parent),
            reference_frame=self.drive_parent,
        )
        line_V_travelled = parent_R_line.inverse() @ (parent_P_base - parent_P_start)
        for line_coordinate, goal_coordinate, constraint_name in [
            (line_V_travelled[0], line_length, "line/progress"),
            (line_V_travelled[1], 0, "line/lateral"),
        ]:
            artifacts.geometry.add_position_constraint(
                expression_current=line_coordinate,
                expression_goal=goal_coordinate,
                cruise_velocity=self.cruise_velocity,
                velocity_scale=VelocityScale.TRANSLATION,
                quadratic_weight=self.weight,
                name=constraint_name,
            )
        parent_V_base_to_goal = parent_P_goal - parent_P_base
        parent_V_base_to_goal.z = 0
        artifacts.error = parent_V_base_to_goal.norm()
        return artifacts


# %% keeping a base from driving


@dataclass(eq=False, repr=False, kw_only=True)
class BaseTranslationLock(Task):
    """
    Keeps the body :attr:`drive` carries from moving along the floor, leaving it free to
    turn.

    It keeps no position: a base something else moved is not driven back to where it
    was. It holds an invariant, so it observes nothing and is always true.
    """

    drive: WheeledDrive
    """
    The drive whose translation is locked.
    """

    weight: float = DefaultWeights.WEIGHT_ABOVE_COLLISION_AVOIDANCE
    """
    Above collision avoidance by default, so that the base does not drive to buy
    clearance either.
    """

    def build_artifacts(self) -> MotionNodeArtifacts:
        """
        :return: The artifacts of this task, which keep the velocity of the base along
            the floor at zero.
        """
        artifacts = MotionNodeArtifacts()
        parent_P_base = self.context.world.compose_forward_kinematics_expression(
            self.drive.parent, self.drive.child
        ).position
        for name, coordinate in [("x", parent_P_base.x), ("y", parent_P_base.y)]:
            artifacts.constraints.add_velocity_eq_constraint(
                velocity_goal=0,
                quadratic_weight=self.weight,
                task_expression=coordinate,
                velocity_scale=VelocityScale.TRANSLATION,
                name=name,
            )
        artifacts.observation = Scalar.const_true()
        return artifacts


# %% putting the base of a robot at a pose


class MobileBasePoseGoal(ABC):
    """
    A node putting the base of a robot at a pose, built for any robot the same way, so
    which kind of node does it can be chosen without knowing what each one needs.
    """

    @classmethod
    @abstractmethod
    def moving_base_of(
        cls, *, robot: AbstractRobot, goal_pose: Pose, threshold: float
    ) -> Self:
        """
        :param robot: The robot whose base is put at `goal_pose`.
        :param goal_pose: Where the root of `robot` should end up.
        :param threshold: How far the base may be from `goal_pose`, in meters and in
            radians, to count as arrived.
        :return: A new node putting the base of `robot` at `goal_pose`.
        """


# %% driving the base along the floor


@dataclass(eq=False, repr=False, kw_only=True)
class DrivenBaseGoal(
    SucceedsOnObservingTrue,
    FailsOnObservingFalse,
    CompositeNode,
    MobileBasePoseGoal,
    BindsGoalReferenceFrame,
    HasGoalPoseParameter,
    HasWeightParameter,
    HasThresholdParameter,
    ABC,
):
    """
    Drives a base along the floor and turns it about the vertical until it stands below
    :attr:`goal_pose`, facing its way. Its threshold holds in meters and in radians.

    The base is moved relative to the body it is attached to, as it is whenever the
    tasks are built, so the goal follows a base moved under another parent while the
    statechart runs. Where the goal lies is read from its reference frame as
    :attr:`goal_binding_policy` says.
    """

    mobile_base: MobileBase
    """
    The base moved, by the drive attaching its robot to its parent.
    """

    root_T_goal_reference_frame: HomogeneousTransformationMatrix | None = (
        expanded_child_field(default=None)
    )
    """
    Differs from :attr:`BindsGoalReferenceFrame.root_T_goal_reference_frame` in being
    created by :meth:`expand` and sent along with this goal once it expanded, since the
    tasks of :attr:`motion` are expressed over it.
    """

    @property
    def goal_reference_frame(self) -> KinematicStructureEntity:
        return self.goal_pose.reference_frame

    @property
    def driven_body(self) -> KinematicStructureEntity:
        """
        :return: The body the drive of :attr:`mobile_base` carries.
        """
        return self.mobile_base.drive.child

    @property
    @abstractmethod
    def motion(self) -> StatechartNode:
        """
        :return: The node running the tasks, once :meth:`_create_motion` created it.
        """

    @abstractmethod
    def _create_motion(self, *, task_parameters: dict[str, Any]) -> None:
        """
        Creates the node running the tasks that move :attr:`driven_body`.

        :param task_parameters: The parameters every task is created with.
        """

    @classmethod
    def moving_base_of(
        cls, *, robot: AbstractRobot, goal_pose: Pose, threshold: float
    ) -> Self:
        """
        Differs from :meth:`MobileBasePoseGoal.moving_base_of` in requiring `robot` to
        have a mobile base.

        :raises RobotWithoutMobileBaseError: If `robot` has no mobile base.
        """
        if not isinstance(robot, HasMobileBase) or robot.mobile_base is None:
            raise RobotWithoutMobileBaseError(robot=robot)
        return cls(
            mobile_base=robot.mobile_base, goal_pose=goal_pose, threshold=threshold
        )

    @property
    def _drive_parent(self) -> KinematicStructureEntity:
        """
        :return: The body :attr:`driven_body` is attached to now.
        """
        return self.driven_body.parent_kinematic_structure_entity

    @property
    def goal_binding_root(self) -> KinematicStructureEntity:
        return self._drive_parent

    def _root_T_goal_reference_frame_to_bind(self) -> HomogeneousTransformationMatrix:
        """
        Differs from
        :meth:`BindsGoalReferenceFrame._root_T_goal_reference_frame_to_bind` in binding
        the matrix :meth:`expand` created, which the tasks are expressed over.
        """
        return self.root_T_goal_reference_frame

    def expand(self) -> None:
        """
        Add the node running the tasks.
        """
        self.root_T_goal_reference_frame = (
            HomogeneousTransformationMatrix.create_with_variables(
                str(self._goal_reference_frame_name)
            )
        )
        self._create_motion(
            task_parameters=dict(
                driven_body=self.driven_body,
                goal_pose=self.goal_pose,
                parent_T_goal_reference_frame=self.root_T_goal_reference_frame,
                weight=self.weight,
                threshold=self.threshold,
            )
        )
        self._add_child_to_statechart(node=self.motion)
        self._succeed_at_its_goal(child=self.motion)

    def build_artifacts(self) -> NodeArtifacts:
        """
        Report the outcome of :attr:`motion`, and express
        :attr:`root_T_goal_reference_frame` relative to the new parent of the base if it
        was moved under another parent, since the tasks are rebuilt against it.

        Where the goal's reference frame was bound is kept.
        """
        if (
            self._goal_reference_frame_binding.kinematic_chain.root
            is not self._drive_parent
        ):
            self._goal_reference_frame_binding.change_root(
                root=self._drive_parent, world=self.context.world
            )
        return NodeArtifacts(
            observation=trinary_if_cases(
                cases=[
                    (self.motion.is_succeeded, Scalar.const_true()),
                    (self.motion.is_failed_or_interrupted, Scalar.const_false()),
                ],
                else_result=Scalar.const_trinary_unknown(),
            )
        )


@dataclass(eq=False, repr=False, kw_only=True)
class HolonomicBaseGoal(DrivenBaseGoal):
    """
    Moves the base to the pose in whatever direction it lies, sideways included, while
    turning it.
    """

    parallel: Parallel = expanded_child_field()
    """
    The parallel running the position and the orientation task.
    """

    @property
    def motion(self) -> StatechartNode:
        return self.parallel

    def _create_motion(self, *, task_parameters: dict[str, Any]) -> None:
        self.parallel = Parallel(
            name=f"{self.name}/parallel",
            nodes=[
                BasePosition(name=f"{self.name}/position", **task_parameters),
                BaseOrientation(name=f"{self.name}/orientation", **task_parameters),
            ],
        )


@dataclass(eq=False, repr=False, kw_only=True)
class TurnInPlaceBaseGoal(DrivenBaseGoal):
    """
    Turns the base on the spot to the orientation of the goal pose.

    The base is not driven, so it keeps whatever distance to the goal position it
    started with.
    """

    parallel: Parallel = expanded_child_field()
    """
    The parallel running the turn and the lock of the drive's translation.
    """

    @property
    def motion(self) -> StatechartNode:
        return self.parallel

    def _create_motion(self, *, task_parameters: dict[str, Any]) -> None:
        self.parallel = Parallel(
            name=f"{self.name}/parallel",
            nodes=[
                BaseOrientation(name=f"{self.name}/orientation", **task_parameters),
                BaseTranslationLock(
                    name=f"{self.name}/translation lock", drive=self.mobile_base.drive
                ),
            ],
        )


@dataclass(eq=False, repr=False, kw_only=True)
class TravelFacingBaseGoal(DrivenBaseGoal, ABC):
    """
    Moves the base to a goal pose facing the way it travels: in one
    :class:`~cramph.composites.Sequence`, it turns towards the goal position, drives
    there with the tasks :meth:`create_driving_tasks` creates, and turns to the goal
    orientation.
    """

    sequence: Sequence = expanded_child_field()
    """
    The sequence running the three steps.
    """

    @abstractmethod
    def create_driving_tasks(
        self, *, task_parameters: dict[str, Any]
    ) -> list[DrivenBaseTask]:
        """
        :param task_parameters: The parameters every task is created with.
        :return: New tasks driving the base to the goal position while keeping it facing
            the goal position.
        """

    @property
    def motion(self) -> StatechartNode:
        return self.sequence

    def _create_motion(self, *, task_parameters: dict[str, Any]) -> None:
        steps = [
            BaseTurnTowardsGoalPosition(name=f"{self.name}/step1", **task_parameters),
            Parallel(
                name=f"{self.name}/step2",
                nodes=self.create_driving_tasks(task_parameters=task_parameters),
            ),
            Parallel(
                name=f"{self.name}/step3",
                nodes=[
                    BasePosition(name=f"{self.name}/step3/position", **task_parameters),
                    BaseOrientation(
                        name=f"{self.name}/step3/orientation", **task_parameters
                    ),
                ],
            ),
        ]
        self.sequence = Sequence(name=f"{self.name}/sequence", nodes=steps)


@dataclass(eq=False, repr=False, kw_only=True)
class DifferentialDriveBaseGoal(TravelFacingBaseGoal):
    """
    Moves the robot to a goal pose using a differential drive, steering towards the goal
    position from wherever the drive has carried the base.
    """

    mobile_base: MobileBase[DifferentialDrive]
    """
    The base moved, by the differential drive attaching its robot to its parent.
    """

    def create_driving_tasks(
        self, *, task_parameters: dict[str, Any]
    ) -> list[DrivenBaseTask]:
        return [
            BasePosition(name=f"{self.name}/step2/position", **task_parameters),
            BaseHeading(name=f"{self.name}/step2/heading", **task_parameters),
        ]


@dataclass(eq=False, repr=False, kw_only=True)
class StraightLineBaseGoal(TravelFacingBaseGoal):
    """
    Moves a base that can drive in any direction to a goal pose along the straight line
    to the goal position, facing along that line while it drives.
    """

    def create_driving_tasks(
        self, *, task_parameters: dict[str, Any]
    ) -> list[DrivenBaseTask]:
        return [
            BaseStraightLinePosition(
                name=f"{self.name}/step2/position", **task_parameters
            ),
            BaseTurnTowardsGoalPosition(
                name=f"{self.name}/step2/heading", **task_parameters
            ),
        ]
