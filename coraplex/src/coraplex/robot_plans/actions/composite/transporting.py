"""
Actions that take an object or open a container from where the robot stands.
"""

from __future__ import annotations

from dataclasses import dataclass

from typing_extensions import Self

from krrood.entity_query_language.factories import a, variable_from, variable
from coraplex.datastructures.enums import ReachFraction
from coraplex.locations.locations import NavigableLocation, ReachabilityLocation
from cramph.context import StatechartContext
from cramph.node import StatechartNode
from coraplex.robot_plans.actions.base import Action, SequentialAction
from coraplex.robot_plans.mixins import (
    HasApproachClearanceParameter,
    HasRetreatDistanceParameter,
)
from coraplex.robot_plans.actions.composite.carrying import CarryAction
from coraplex.robot_plans.actions.composite.facing import FaceAndLookAtAction
from coraplex.robot_plans.actions.core.container import OpenAction
from coraplex.robot_plans.actions.core.navigation import (
    FaceAtAction,
    LookAtAction,
    NavigateAction,
    PathPlanningNavigateAction,
)
from coraplex.querying.grasp_closeness import GraspsByCloseness
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from coraplex.robot_plans.actions.core.placing import PlaceAction
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction, ParkArmsAction
from krrood.entity_query_language.query.match import Match
from semantic_digital_twin.robots.robot_parts import Arm
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.collision_checking.collision_matrix import CollisionRule
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.semantic_annotations.mixins import HasRootBody, IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Floor,
    Handle,
)
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Point3,
    Pose,
    Pose2D,
    Vector3,
)

# %% actions running other actions as their steps


@dataclass(eq=False, repr=False, kw_only=True)
class TransportAction(SequentialAction):
    """
    Picks an object up with one step and puts it down with another.
    """

    pick_up: MoveAndPickUpAction
    """
    The step that picks the object up.
    """

    place: MoveAndPlaceAction
    """
    The step that puts down what :attr:`pick_up` picked up.
    """

    @classmethod
    def from_graspable_by_closest_grasps(
        cls,
        graspable: IsGraspable,
        goal_pose: Pose,
        arm: Arm,
        context: StatechartContext,
        number_of_grasps: int = GraspsByCloseness.number_of_grasps,
    ) -> Self:
        """
        A transport that takes `graspable` to `goal_pose`, standing wherever each step
        can be carried out from and taking the object by the grasps closest to the robot
        there.

        :param graspable: The object to transport.
        :param goal_pose: Where to put the object down.
        :param arm: The arm that carries the object.
        :param context: The context of the plan the steps run in, whose robot performs
            them.
        :param number_of_grasps: How many of the object's grasps closest to a standing
            pose are tried from there.
        :return: The transport, standing near the object to pick it up and near the
            target to place it.
        """
        return cls(
            pick_up=MoveAndPickUpAction.from_graspable_by_closest_grasps(
                graspable=graspable,
                arm=arm,
                context=context,
                number_of_grasps=number_of_grasps,
            ),
            place=MoveAndPlaceAction.from_open_standing_position(
                standing_position=variable(
                    Pose2D,
                    domain=ReachabilityLocation(
                        target_pose=goal_pose, arm=arm, context=context
                    ),
                ),
                graspable=graspable,
                goal_pose=goal_pose,
                arm=arm,
            ),
        )

    def create_steps(self) -> list[StatechartNode]:
        return [
            ParkArmsAction(arms=self.robot.all_arms),
            self.pick_up,
            ParkArmsAction(arms=self.robot.all_arms),
            self.place,
            ParkArmsAction(arms=self.robot.all_arms),
        ]


@dataclass(eq=False, repr=False, kw_only=True)
class PickAndPlaceAction(SequentialAction):
    """
    Picks an object up with one step and puts it down with another, without moving the
    base of the robot.
    """

    pick_up: PickUpAction
    """
    The step that picks the object up.
    """

    place: PlaceAction
    """
    The step that puts down what :attr:`pick_up` picked up.
    """

    def create_steps(self) -> list[StatechartNode]:
        return [
            self.pick_up,
            self.place,
        ]


@dataclass(eq=False, repr=False, kw_only=True)
class MoveAndPlaceAction(SequentialAction):
    """
    Carries the object upright to where the robot stands, faces the target and places
    the object there.
    """

    carry: CarryAction
    """
    The step carrying the object to where the robot stands while placing.
    """

    face_and_look_at: FaceAndLookAtAction
    """
    The turn towards the target and the look at it.
    """

    place: PlaceAction
    """
    The step that puts the object down.
    """

    @classmethod
    def from_standing_position(
        cls,
        *,
        standing_position: Pose2D,
        graspable: IsGraspable,
        goal_pose: Pose,
        arm: Arm,
        place_type: type[PlaceAction] = PlaceAction,
    ) -> Self:
        """
        :param standing_position: Where the robot stands while placing.
        :param graspable: The object to put down.
        :param goal_pose: Where to put the object down.
        :param arm: The arm that holds the object.
        :param place_type: The :class:`PlaceAction` class to build the place step
            from, such as
            :class:`~coraplex.robot_plans.actions.core.placing.YawKeepingPlaceAction`
            to keep the held object's yaw instead of taking the yaw of the goal pose.
        :return: The step placing the object from `standing_position`.
        """
        return cls(
            carry=CarryAction(
                navigate=NavigateAction(planar_goal_pose=standing_position),
                holding_arms=[arm],
            ),
            face_and_look_at=FaceAndLookAtAction(
                face_at=FaceAtAction(look_target=goal_pose),
                look_at=LookAtAction(look_target=goal_pose),
            ),
            place=place_type(arm=arm, graspable=graspable, goal_pose=goal_pose),
        )

    @classmethod
    def from_open_standing_position(
        cls,
        *,
        standing_position: Pose2D,
        graspable: IsGraspable,
        goal_pose: Pose,
        arm: Arm,
        place_type: type[PlaceAction] = PlaceAction,
    ) -> Match:
        """
        :param standing_position: Where the robot stands while placing, left open as a
            variable whose domain holds the standing poses to try.
        :param graspable: The object to put down.
        :param goal_pose: Where to put the object down.
        :param arm: The arm that holds the object.
        :param place_type: The :class:`PlaceAction` class to build the place step
            from.
        :return: The step placing the object, standing at each standing pose in turn.
        """
        return a(cls)(
            carry=a(CarryAction)(
                navigate=a(NavigateAction)(planar_goal_pose=standing_position),
                holding_arms=[arm],
            ),
            face_and_look_at=a(FaceAndLookAtAction)(
                face_at=a(FaceAtAction)(look_target=goal_pose),
                look_at=a(LookAtAction)(look_target=goal_pose),
            ),
            place=a(place_type)(arm=arm, graspable=graspable, goal_pose=goal_pose),
        )

    def create_steps(self) -> list[StatechartNode]:
        return [
            self.carry,
            self.face_and_look_at,
            self.place,
        ]


@dataclass(eq=False, repr=False, kw_only=True)
class MoveAndPickUpAction(SequentialAction):
    """
    Navigates to where the robot stands, faces the object and picks it up.
    """

    navigate: NavigateAction
    """
    The step to where the robot stands while picking up.
    """

    face_and_look_at: FaceAndLookAtAction
    """
    The turn towards the object and the look at it.
    """

    pick_up: PickUpAction
    """
    The step that picks the object up.
    """

    @classmethod
    def from_standing_position(
        cls,
        standing_position: Pose2D,
        grasp: GraspCandidate,
        arm: Arm,
        approach_clearance: float = HasApproachClearanceParameter.approach_clearance,
        retreat_distance: float = HasRetreatDistanceParameter.retreat_distance,
    ) -> Self:
        """
        :param standing_position: Where the robot stands while picking up.
        :param grasp: The grasp to take hold by, which also names the object.
        :param arm: The arm to pick up with.
        :param approach_clearance: How far from the grasp the gripper approaches from.
        :param retreat_distance: How far the gripper retreats with the object.
        :return: The step picking the object up from `standing_position`.
        """
        object_pose = Pose(reference_frame=grasp.graspable.root)
        return cls(
            navigate=NavigateAction(planar_goal_pose=standing_position),
            face_and_look_at=FaceAndLookAtAction(
                face_at=FaceAtAction(look_target=object_pose),
                look_at=LookAtAction(look_target=object_pose),
            ),
            pick_up=PickUpAction(
                grasp_candidate=grasp,
                arm=arm,
                approach_clearance=approach_clearance,
                retreat_distance=retreat_distance,
            ),
        )

    @classmethod
    def from_graspable_by_closest_grasps(
        cls,
        graspable: IsGraspable,
        arm: Arm,
        context: StatechartContext,
        number_of_grasps: int = GraspsByCloseness.number_of_grasps,
        *,
        free_floor_clearance: float | None = None,
    ) -> Match:
        """
        A pick-up of `graspable`, standing wherever it can be reached from and taking it
        by the grasps closest to the robot there, the closest first.

        :param graspable: The object to pick up.
        :param arm: The arm to pick up with.
        :param context: The context of the plan the steps run in, whose robot performs
            them.
        :param number_of_grasps: How many of the object's grasps closest to a standing
            pose are tried from there.
        :param free_floor_clearance: If given, the robot stands only on the free floor,
            this much further than its radius from obstacles, in meters.
        :return: The pick-up, with the standing pose and the grasp left open.
        """
        object_pose = Pose(reference_frame=graspable.root)
        reachable = ReachabilityLocation(
            target_pose=object_pose, arm=arm, context=context
        )
        standing_position = variable(
            Pose2D,
            domain=(
                reachable
                if free_floor_clearance is None
                else NavigableLocation(
                    location=reachable,
                    context=context,
                    floors=context.world.get_semantic_annotations_by_type(Floor),
                    obstacle_clearance=free_floor_clearance,
                )
            ),
        )
        return cls.from_open_standing_position(
            standing_position=standing_position,
            graspable=graspable,
            arm=arm,
            number_of_grasps=number_of_grasps,
        )

    @classmethod
    def from_open_standing_position(
        cls,
        *,
        standing_position: Pose2D,
        graspable: IsGraspable,
        arm: Arm,
        number_of_grasps: int = GraspsByCloseness.number_of_grasps,
        maximum_grasp_width: float | None = None,
    ) -> Match:
        """
        :param standing_position: Where the robot stands while picking up, left open as
            a variable whose domain holds the standing poses to try.
        :param graspable: The object to pick up.
        :param arm: The arm to pick up with.
        :param number_of_grasps: How many of the object's grasps closest to a standing
            pose are tried from there.
        :param maximum_grasp_width: See :attr:`GraspsByCloseness.maximum_grasp_width`.
        :return: The pick-up, standing at each standing pose in turn and taking the
            object by the grasps closest to the robot there, the closest first.
        """
        object_pose = Pose(reference_frame=graspable.root)
        return a(cls)(
            navigate=a(NavigateAction)(planar_goal_pose=standing_position),
            face_and_look_at=a(FaceAndLookAtAction)(
                face_at=a(FaceAtAction)(look_target=object_pose),
                look_at=a(LookAtAction)(look_target=object_pose),
            ),
            pick_up=a(PickUpAction)(
                grasp_candidate=variable_from(
                    GraspsByCloseness(
                        graspable=graspable,
                        standing_position=standing_position,
                        number_of_grasps=number_of_grasps,
                        maximum_grasp_width=maximum_grasp_width,
                    )
                ),
                arm=arm,
            ),
        )

    def create_steps(self) -> list[StatechartNode]:
        return [
            self.navigate,
            self.face_and_look_at,
            self.pick_up,
        ]


@dataclass(eq=False, repr=False, kw_only=True)
class MoveAndOpenAction(SequentialAction):
    """
    Navigates to where the robot stands, faces the handle and opens its container.
    """

    navigate: NavigateAction
    """
    The step to where the robot stands while opening.
    """

    face_and_look_at: FaceAndLookAtAction
    """
    The turn towards the handle and the look at it.
    """

    open_container: OpenAction
    """
    The step that opens the container.
    """

    @classmethod
    def from_standing_position(
        cls, standing_position: Pose2D, grasp: GraspCandidate, arm: Arm
    ) -> Self:
        """
        :param standing_position: Where the robot stands while opening.
        :param grasp: The grasp to take the handle by, which also names the handle.
        :param arm: The arm to open with.
        :return: The step opening the container from `standing_position`.
        """
        handle_pose = Pose(reference_frame=grasp.graspable.root)
        return cls(
            navigate=NavigateAction(planar_goal_pose=standing_position),
            face_and_look_at=FaceAndLookAtAction(
                face_at=FaceAtAction(look_target=handle_pose),
                look_at=LookAtAction(look_target=handle_pose),
            ),
            open_container=OpenAction(grasp_candidate=grasp, arm=arm),
        )

    @classmethod
    def from_handle_by_closest_grasps(
        cls,
        handle: Handle,
        arm: Arm,
        context: StatechartContext,
        number_of_grasps: int = GraspsByCloseness.number_of_grasps,
    ) -> Match:
        """
        An opening of the container `handle` belongs to, standing wherever the handle
        can be worked from and taking it by the grasps closest to the robot there, the
        closest first.

        :param handle: The handle of the container to open.
        :param arm: The arm to open with.
        :param context: The context of the plan the steps run in, whose robot performs
            them.
        :param number_of_grasps: How many of the handle's grasps closest to a standing
            pose are tried from there.
        :return: The opening, with the standing pose and the grasp left open.
        """
        handle_pose = Pose(reference_frame=handle.root)
        standing_position = variable(
            Pose2D,
            domain=ReachabilityLocation(
                target_pose=handle_pose,
                arm=arm,
                reach_fraction=ReachFraction.ACCESSING,
                context=context,
            ),
        )
        return a(cls)(
            navigate=a(NavigateAction)(planar_goal_pose=standing_position),
            face_and_look_at=a(FaceAndLookAtAction)(
                face_at=a(FaceAtAction)(look_target=handle_pose),
                look_at=a(LookAtAction)(look_target=handle_pose),
            ),
            open_container=a(OpenAction)(
                grasp_candidate=variable_from(
                    GraspsByCloseness(
                        graspable=handle,
                        standing_position=standing_position,
                        number_of_grasps=number_of_grasps,
                    )
                ),
                arm=arm,
            ),
        )

    def create_steps(self) -> list[StatechartNode]:
        return [
            self.navigate,
            self.face_and_look_at,
            self.open_container,
        ]


# %% manipulating at a standing pose


@dataclass(eq=False, repr=False, kw_only=True)
class ManipulationAtStandingPoseAction(SequentialAction):
    """
    Drives around the furniture and walls, avoiding collisions, to one base radius in
    front of where the robot stands for a manipulation, raises the torso, performs the
    manipulation, which drives the last stretch, backs straight out by
    :attr:`back_out_distance`, and parks all arms and lowers the torso.

    .. note:: The standing pose may lie closer to the furniture than a planned path
        keeps the base.
    """

    standing_pose: Pose2D
    """
    Where the robot's base stands while it performs :attr:`manipulation`.
    """

    manipulated_location: Pose
    """
    Where the manipulation reaches to: the object it picks up or the place it puts the
    object down.
    """

    manipulation: Action
    """
    What the robot does with its arm once it stands at :attr:`standing_pose`, starting
    with driving there.
    """

    arm: Arm
    """
    The arm that performs :attr:`manipulation`.
    """

    manipulated_object: HasRootBody
    """
    The object :attr:`arm` picks up or puts down.
    """

    obstacle_clearance: float
    """
    How much further than its radius the base keeps away from the furniture on the way
    to the approach pose, in meters.
    """

    back_out_distance: float = 0.5
    """
    How far, in meters, the robot backs straight out after the manipulation, so that
    driving on does not sweep its base or arm into what it just manipulated.
    """

    def create_temporary_collision_rules(self) -> list[CollisionRule]:
        """
        Differs from :meth:`Action.create_temporary_collision_rules` in allowing
        :attr:`arm`, whose wrist comes close to what its gripper grasps, to touch
        :attr:`manipulated_object`.
        """
        return [
            AllowCollisionBetweenGroups(
                body_group_a=self.arm.bodies_with_collision,
                body_group_b=[self.manipulated_object.root],
            )
        ]

    def create_steps(self) -> list[StatechartNode | Match]:
        return [
            a(PathPlanningNavigateAction)(
                planar_goal_pose=self.approach_pose(),
                obstacle_clearance=self.obstacle_clearance,
            ),
            MoveTorsoAction(torso_state=TorsoState.HIGH),
            self.manipulation,
            NavigateAction(planar_goal_pose=self.back_out_heading()),
            ParkArmsAction(arms=self.robot.all_arms),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    def approach_pose(self) -> Pose2D:
        """
        :return: The pose one base radius behind :attr:`standing_pose`, seen from
            :attr:`manipulated_location`, facing as the standing pose does.
        """
        # A standing pose right at the manipulated location leaves no direction to
        # step back in; the step back then has no length and the robot drives there.
        root = self.world.root
        world_T_standing = self.world.transform(self.standing_pose.pose, root)
        world_P_standing = world_T_standing.position
        world_P_manipulated = self.world.transform(
            self.manipulated_location, root
        ).position
        world_V_step_back = Vector3(
            x=world_P_standing.x - world_P_manipulated.x,
            y=world_P_standing.y - world_P_manipulated.y,
            z=0,
            reference_frame=root,
        )
        world_V_step_back.scale(self.robot.mobile_base.base_radius)
        return Pose2D.from_pose(
            Pose(
                position=world_P_standing + world_V_step_back,
                orientation=world_T_standing.orientation,
                reference_frame=root,
            )
        )

    def back_out_heading(self) -> Pose2D:
        """
        :return: The heading :attr:`back_out_distance` straight behind the robot,
            relative to wherever the manipulation left it, with its front kept facing
            the way it faces, so the arm moves away from what it manipulated.
        """
        mobile_base = self.robot.mobile_base
        base_P_back_out = Point3(reference_frame=self.robot.root) + (
            -mobile_base.forward_axis * self.back_out_distance
        )
        return Pose2D.from_pose(
            HomogeneousTransformationMatrix.from_point_rotation_matrix(
                point=base_P_back_out,
                rotation_matrix=mobile_base.base_R_front,
                reference_frame=self.robot.root,
            ).pose
        )
