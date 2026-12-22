"""
What the plan needs from the robot's arm: picking an object up and setting it down.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from datetime import timedelta

import numpy as np
from coraplex.datastructures.enums import GripperContact
from coraplex.querying.grasp_closeness import GraspsByCloseness
from coraplex.robot_plans.actions.core.navigation import NavigateAction
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from coraplex.robot_plans.actions.core.placing import PlaceAction
from coraplex.robot_plans.actions.core.robot_body import (
    MoveTorsoAction,
    ParkArmsAction,
)
from cramph.composites import Parallel, Sequence
from krrood.entity_query_language.factories import a, variable, variable_from
from krrood.entity_query_language.predicate import RenderedFields, SymbolicFunction
from krrood.entity_query_language.verbalization.fragments.base import (
    VerbalizationFragment,
)
from krrood.entity_query_language.verbalization.vocabulary.parts_of_speech import (
    FunctionVerbalizationTemplates,
)
from giskardpy.motion_statechart.monitors.monitors import LocalMinimumReached
from giskardpy.motion_statechart.monitors.progress_monitors import Stalled
from giskardpy.motion_statechart.tasks.collision_avoidance import (
    UpdateTemporaryCollisionRules,
)
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Pose3Dimensional,
)
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
    AvoidCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.definitions import GripperState, TorsoState
from semantic_digital_twin.datastructures.joint_state import JointState
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.semantic_annotations.mixins import HasRootBody, IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    DishwasherTab,
    Door,
    ShelfLayer,
    TrashCan,
)
from typing_extensions import TYPE_CHECKING

from m1.exceptions import ObjectNotPickedUp
from m1.scene import KitchenFurniture, KitchenScene, SpotOnSurface

if TYPE_CHECKING:
    from cramph.node import StatechartNode
    from krrood.entity_query_language.query.match import Match
    from semantic_digital_twin.robots.robot_parts import AbstractRobot, Arm, EndEffector
    from semantic_digital_twin.collision_checking.collision_matrix import CollisionRule
    from semantic_digital_twin.world_description.world_entity import Body

# %% where an object goes


@dataclass(kw_only=True)
class PlacementTarget:
    """
    Where the robot sets an object down; the exact pose is left to the manipulation.
    """

    support: HasRootBody
    """
    What the object is set down on, such as a table or a shelf layer, or the trash can
    it is dropped into.
    """

    neighbour: HasRootBody | None = None
    """
    The object on :attr:`support` the object is set down next to; ``None`` for any free
    spot.
    """


# %% the interface


class Manipulation(ABC):
    """
    How the robot's arm handles objects.

    Its steps begin with the robot standing before the furniture, and may move the base
    from there. They end with the arm parked, so that the robot can drive on.
    """

    @abstractmethod
    def create_picking_up_steps(
        self, *, picked_object: IsGraspable, support: HasRootBody, arm: Arm
    ) -> list[StatechartNode | Match]:
        """
        :param picked_object: The object, where the robot saw it.
        :param support: What the object stands on, such as a table.
        :param arm: The arm that takes the object, parked and holding nothing.
        :return: The steps after which ``arm`` holds ``picked_object``, at least one.
        """

    @abstractmethod
    def create_placing_steps(
        self, *, held_object: IsGraspable, target: PlacementTarget, arm: Arm
    ) -> list[StatechartNode | Match]:
        """
        :param held_object: The object ``arm`` holds.
        :param target: Where the object goes.
        :param arm: The arm that holds the object, parked.
        :return: The steps after which the object is at ``target`` and ``arm`` holds
            nothing, at least one.
        """


# %% the placeholder


class ManipulationPlaceholder(Manipulation):
    """
    Stands in for the manipulation: the robot only parks its arm, and every object stays
    where it is.
    """

    def create_picking_up_steps(
        self, *, picked_object: IsGraspable, support: HasRootBody, arm: Arm
    ) -> list[StatechartNode | Match]:
        return [ParkArmsAction(arms=[arm])]

    def create_placing_steps(
        self, *, held_object: IsGraspable, target: PlacementTarget, arm: Arm
    ) -> list[StatechartNode | Match]:
        return [ParkArmsAction(arms=[arm])]


# %% setting an object down without touching anything but its support


@dataclass(eq=False, repr=False, kw_only=True)
class PlaceOntoSupportAction(PlaceAction):
    """
    A :class:`PlaceAction` whose gripper and held object keep clear of everything but
    :attr:`support`, such as the walls, the doors and the other objects of a cupboard.
    """

    support: HasRootBody
    """
    What the object is set down on, the only thing the gripper and the object may touch.
    """

    def create_temporary_collision_rules(self) -> list[CollisionRule]:
        """
        Unlike :meth:`PlaceAction.create_temporary_collision_rules`, lets the gripper of
        :attr:`arm` and the held object touch only :attr:`support`.
        """
        return [
            AllowCollisionBetweenGroups(
                body_group_a=[
                    *self.arm.end_effector.bodies_with_collision,
                    self.graspable.root,
                ],
                body_group_b=[self.support.root],
            )
        ]


# %% lifting an object as far as the robot can


@dataclass(eq=False, repr=False, kw_only=True)
class PickUpWithinReachAction(PickUpAction):
    """
    A :class:`PickUpAction` whose lift ends either at the retreat pose or, should a
    joint limit stop the hand short of it, wherever the hand stopped rising.
    """

    lift_stall_timeout: timedelta = timedelta(seconds=LocalMinimumReached.minimum_time)
    """
    How long the hand has to stop approaching the retreat pose for the lift to count as
    done; shorter than the executor's stall detection, which would fail the plan.
    """

    taken_grasps: dict[IsGraspable, GraspCandidate]
    """
    Where the grasp of every object this action picked up is recorded, once it ended.
    """

    def on_end(self) -> None:
        """
        Like :meth:`PickUpAction.on_end`, also recording the grasp taken in
        :attr:`taken_grasps`.
        """
        super().on_end()
        self.taken_grasps[self.grasp_candidate.graspable] = self.grasp_candidate

    def create_steps(self) -> list[StatechartNode]:
        """
        Like :meth:`PickUpAction.create_steps`, with the lift also done once it stalls.
        """
        *grasp_steps, lift = super().create_steps()
        return [
            *grasp_steps,
            Parallel(
                nodes=[
                    lift,
                    Stalled(monitored_node=lift, timeout=self.lift_stall_timeout),
                ],
                minimum_success=1,
            ),
        ]


# %% the grasps of an object standing on a table


@dataclass(eq=False, kw_only=True)
class TableGraspsByCloseness(SymbolicFunction):
    """
    The upright grasps of :class:`~coraplex.querying.grasp_closeness.GraspsByCloseness`,
    whose hand keeps its top up, each moved to the middle of the object and raised until
    the closed gripper stays clear of the table, the closest first.
    """

    graspable: IsGraspable
    """
    The object standing on the table.
    """

    standing_position: Pose2Dimensional
    """
    Where the robot stands while taking one of the grasps.
    """

    arm: Arm
    """
    The arm that takes the grasp.
    """

    table_clearance: float
    """
    How far above the bottom of the object the lowest point of the closed gripper
    stays, in meters.
    """

    number_of_grasps: int
    """
    How many of the closest grasps are offered.
    """

    def __call__(self) -> list[GraspCandidate]:
        world = self.graspable.root._world
        upright_grasps = [
            grasp
            for grasp in GraspsByCloseness(
                graspable=self.graspable,
                standing_position=self.standing_position,
                number_of_grasps=None,
            )()
            if world.transform(
                spatial_object=grasp.grasp_pose, target_frame=world.root
            ).to_np()[2, 2]
            >= 0.0
        ]
        return [
            ArmManipulation.raise_grasp_clear_of_table(
                grasp=ArmManipulation.move_grasp_to_middle(grasp=grasp),
                arm=self.arm,
                table_clearance=self.table_clearance,
            )
            for grasp in upright_grasps[: self.number_of_grasps]
        ]

    @classmethod
    def _verbalization_fragment_(
        cls, *, fields: RenderedFields
    ) -> VerbalizationFragment:
        """
        :param fields: The rendered fragment for each field.
        :return: The noun phrase *"the table grasps by closeness of <graspable> and
            <standing position>"*.
        """
        return FunctionVerbalizationTemplates.possessive(
            fields["graspable"], fields["standing_position"], function_class=cls
        )


# %% where on a surface an object is set down


@dataclass(kw_only=True)
class SurfaceSpot:
    """
    A point on the top of a surface, in the frame of the surface's body, together with
    the direction the hand reaches it from.
    """

    surface: Body
    """
    The body whose top the object is set down on.
    """

    position: np.ndarray
    """
    The x and y of the point, in the frame of :attr:`surface`.
    """

    approach_direction: np.ndarray
    """
    The horizontal unit vector the hand moves along to reach the point, in the frame of
    :attr:`surface`.
    """

    @property
    def approach_yaw(self) -> float:
        """
        The way the hand points to reach the point, about the z axis of :attr:`surface`.
        """
        return float(np.arctan2(self.approach_direction[1], self.approach_direction[0]))

    @property
    def sideways_direction(self) -> np.ndarray:
        """
        The horizontal unit vector to the left of :attr:`approach_direction`.
        """
        return np.array([-self.approach_direction[1], self.approach_direction[0]])

    @property
    def depth_from_middle(self) -> float:
        """
        How far along :attr:`approach_direction` the point lies from the middle of
        :attr:`surface`, in meters.
        """
        box = self.surface.collision.bounding_box_collection_in_frame(
            reference_frame=self.surface
        ).bounding_box()
        middle = np.array([box.min_x + box.max_x, box.min_y + box.max_y]) / 2
        return float((self.position - middle) @ self.approach_direction)

    def moved_inward(self, *, depth: float) -> SurfaceSpot:
        """
        :param depth: How far to move the point along :attr:`approach_direction`, in
            meters.
        :return: The point moved ``depth`` along :attr:`approach_direction`.
        """
        return SurfaceSpot(
            surface=self.surface,
            position=self.position + depth * self.approach_direction,
            approach_direction=self.approach_direction,
        )

    def moved_beside(self, *, neighbour: HasRootBody, spacing: float) -> SurfaceSpot:
        """
        :param neighbour: An object standing on :attr:`surface`.
        :param spacing: How far from ``neighbour`` the point lies, in meters.
        :return: The point ``spacing`` beside ``neighbour``, across
            :attr:`approach_direction` and towards the middle of :attr:`surface`.
        """
        world = self.surface._world
        neighbour_position = world.transform(
            spatial_object=neighbour.root.global_pose, target_frame=self.surface
        ).position.to_np()[:2]
        box = self.surface.collision.bounding_box_collection_in_frame(
            reference_frame=self.surface
        ).bounding_box()
        middle = np.array([box.min_x + box.max_x, box.min_y + box.max_y]) / 2
        towards_middle = np.sign(
            (middle - neighbour_position) @ self.sideways_direction
        )
        return SurfaceSpot(
            surface=self.surface,
            position=neighbour_position
            + (towards_middle or 1.0) * spacing * self.sideways_direction,
            approach_direction=self.approach_direction,
        )

    def compute_resting_pose(
        self, *, grasp: GraspCandidate, height_above_surface: float = 0.0
    ) -> Pose3Dimensional:
        """
        :param grasp: The grasp the object is held by.
        :param height_above_surface: How far above the top of :attr:`surface` the
            bottom of the object is, in meters.
        :return: The pose, in the world frame, of the object standing on the point,
            turned so that the hand holding it points along :attr:`approach_direction`.
        """
        approach_x, approach_y = grasp.grasp_pose.to_np()[:2, 0]
        spot = SpotOnSurface(
            x=float(self.position[0]),
            y=float(self.position[1]),
            yaw=self.approach_yaw - float(np.arctan2(approach_y, approach_x)),
        )
        resting_pose = spot.compute_resting_pose(
            surface=self.surface, body=grasp.graspable.root
        )
        resting_pose.z = resting_pose.z + height_above_surface
        world = self.surface._world
        return world.transform(spatial_object=resting_pose, target_frame=world.root)

    def compute_standing_pose(self, *, distance: float) -> Pose2Dimensional:
        """
        :param distance: How far the robot's base stands back from the point, in meters.
        :return: Where the robot's base stands on the floor, ``distance`` back from the
            point against :attr:`approach_direction` and facing along it, in the world
            frame.
        """
        world = self.surface._world
        x, y = self.position - distance * self.approach_direction
        return Pose2Dimensional.from_pose(
            pose=world.transform(
                spatial_object=Pose3Dimensional.from_xyz_rpy(
                    x=float(x),
                    y=float(y),
                    yaw=self.approach_yaw,
                    reference_frame=self.surface,
                ),
                target_frame=world.root,
            )
        )


# %% the manipulation with the arm


@dataclass(kw_only=True)
class ArmManipulation(Manipulation):
    """
    Picks objects up and sets them down with the robot's arm, letting the robot touch
    the object while it handles it.
    """

    robot: AbstractRobot
    """
    The robot whose arm handles the objects.
    """

    scene: KitchenScene
    """
    The kitchen, which says how far the robot raises its torso for each shelf layer.
    """

    standing_distance: float = 0.7
    """
    How far the robot's base stands from what it reaches for in front of it, in meters.
    """

    backing_away_distance: float = 0.2
    """
    How far the robot drives back after handling an object before it parks the arm
    fully, in meters, so the arm does not sweep over the objects beside it.
    """

    gripper_clearance_share_of_height: float = 0.1
    """
    How far the gripper stays above the table an object is picked up from, as a share
    of the object's height: at the grasp, the lowest point of the closed gripper stays
    that far above the bottom of the object, and the gripper avoids the table only
    closer than that.
    """

    grasp_position_threshold: float = 0.02
    """
    How close the hand comes to the grasp before the gripper closes, in meters. Looser
    than the default of :class:`PickUpAction`, which the real hand did not reach with a
    box between its fingers.
    """

    shelf_standing_distance: float = 0.75
    """
    How far before the front edge of a shelf layer the robot's base stands to set an
    object down on it, in meters, so the object in the parked hand stays in front of the
    open doors.
    """

    shelf_lining_up_distance: float = 1.2
    """
    How far before the front edge of a shelf layer the robot's base lines up with the
    opening, to drive in between the open doors from straight ahead, in meters.
    """

    shelf_spot_depth: float = -0.08
    """
    How far into the cupboard from the middle of a shelf layer an object is set down, in
    meters; a negative depth is towards the opening.
    """

    table_edge_inset: float = 0.15
    """
    How far in from the edge of a table nearest to the robot an object is set down, in
    meters.
    """

    release_height: float = 0.01
    """
    How far above a table or shelf layer the bottom of an object is when the hand lets
    go of it, in meters, so that an error in height drops it rather than pushing it in.
    """

    neighbour_spacing: float = 0.15
    """
    How far from its neighbour an object is set down, between their origins, in meters.
    """

    trash_approach_yaw: float = np.pi
    """
    Which way the robot faces the trash can to drop an object into it, as a yaw in the
    trash can's frame: from the room's side, the only one with room for the base.
    """

    drop_clearance: float = 0.05
    """
    How far above the trash can's rim the bottom of a dropped object is when it is let
    go, in meters.
    """

    held_grasps: dict[IsGraspable, GraspCandidate] = field(default_factory=dict)
    """
    The grasp each object the robot picked up and holds is held by.
    """

    number_of_grasps: int = 3
    """
    How many of the grasps closest to the robot a pick-up tries, one after the other,
    until one succeeds; a dishwasher tab is only ever taken by the closest one.
    """

    def create_picking_up_steps(
        self, *, picked_object: IsGraspable, support: HasRootBody, arm: Arm
    ) -> list[StatechartNode | Match]:
        object_position = picked_object.root.global_pose.position.to_np()
        robot_position = self.robot.root.global_pose.position.to_np()
        world = picked_object.root._world
        approach = Pose3Dimensional.from_xyz_rpy(
            x=float(object_position[0]),
            y=float(object_position[1]),
            z=float(object_position[2]),
            yaw=float(
                np.arctan2(
                    object_position[1] - robot_position[1],
                    object_position[0] - robot_position[0],
                )
            ),
            reference_frame=world.root,
        )
        taking_pose = self.compute_reaching_pose(
            target_pose=approach, distance=self.standing_distance
        )
        box = picked_object.root.collision.bounding_box_collection_in_frame(
            reference_frame=picked_object.root
        ).bounding_box()
        table_clearance = self.gripper_clearance_share_of_height * (
            box.max_z - box.min_z
        )
        return [
            MoveTorsoAction(torso_state=TorsoState.LOW),
            ParkArmsAction(arms=[arm]),
            NavigateAction(planar_goal_pose=taking_pose),
            self.allow_touching(
                handled_object=picked_object,
                kept_distances=(
                    AvoidCollisionBetweenGroups(
                        body_group_a=list(arm.end_effector.bodies_with_collision),
                        body_group_b=support.bodies_with_collision,
                        buffer_zone_distance=table_clearance,
                    ),
                ),
                steps=[
                    MoveTorsoAction(torso_state=TorsoState.HIGH),
                    a(PickUpWithinReachAction)(
                        grasp_candidate=variable_from(
                            TableGraspsByCloseness(
                                graspable=picked_object,
                                standing_position=variable(
                                    Pose2Dimensional, domain=[taking_pose]
                                ),
                                arm=arm,
                                table_clearance=table_clearance,
                                number_of_grasps=(
                                    1
                                    if isinstance(picked_object, DishwasherTab)
                                    else self.number_of_grasps
                                ),
                            )
                        ),
                        gripper_contact=GripperContact.GRASPED_OBJECT_ONLY,
                        arm=arm,
                        position_threshold=self.grasp_position_threshold,
                        taken_grasps=self.held_grasps,
                    ),
                    ParkArmsAction(arms=[arm]),
                    NavigateAction(
                        planar_goal_pose=self.compute_reaching_pose(
                            target_pose=approach,
                            distance=self.standing_distance
                            + self.backing_away_distance,
                        )
                    ),
                ],
            ),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    def create_placing_steps(
        self, *, held_object: IsGraspable, target: PlacementTarget, arm: Arm
    ) -> list[StatechartNode | Match]:
        if held_object not in self.held_grasps:
            raise ObjectNotPickedUp(held_object=held_object)
        grasp = self.held_grasps.pop(held_object)
        if isinstance(target.support, TrashCan):
            return self.create_dropping_steps(
                held_object=held_object, trash_can=target.support, grasp=grasp, arm=arm
            )
        if isinstance(target.support, Door):
            return self.create_door_placing_steps(
                held_object=held_object, door=target.support, grasp=grasp, arm=arm
            )
        if isinstance(target.support, ShelfLayer):
            return self.create_shelving_steps(
                held_object=held_object, target=target, grasp=grasp, arm=arm
            )
        spot = self.compute_table_spot(support=target.support)
        if target.neighbour is not None:
            spot = spot.moved_beside(
                neighbour=target.neighbour, spacing=self.neighbour_spacing
            )
        standing_pose = spot.compute_standing_pose(distance=self.standing_distance)
        return [
            self.allow_touching(
                handled_object=held_object,
                steps=[
                    NavigateAction(planar_goal_pose=standing_pose),
                    MoveTorsoAction(torso_state=TorsoState.HIGH),
                    PlaceAction(
                        arm=arm,
                        graspable=held_object,
                        goal_pose=spot.compute_resting_pose(
                            grasp=grasp, height_above_surface=self.release_height
                        ),
                    ),
                ],
            ),
            ParkArmsAction(arms=[arm]),
            NavigateAction(
                planar_goal_pose=spot.compute_standing_pose(
                    distance=self.standing_distance + self.backing_away_distance
                )
            ),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    def create_door_placing_steps(
        self,
        *,
        held_object: IsGraspable,
        door: Door,
        grasp: GraspCandidate,
        arm: Arm,
    ) -> list[StatechartNode | Match]:
        """
        :param held_object: The object ``arm`` holds.
        :param door: The door, opened down so its inner side faces up.
        :param grasp: The grasp the object is held by.
        :param arm: The arm that holds the object, parked.
        :return: The steps setting the object down on the inner side of ``door``,
            :attr:`table_edge_inset` in from its edge nearest to the robot, and backing
            away.
        """
        world = door.root._world
        box = door.root.collision.bounding_box_collection_in_frame(
            reference_frame=world.root
        ).bounding_box()
        robot_position = self.robot.root.global_pose.position.to_np()[:2]
        position = np.clip(
            robot_position,
            [box.min_x + self.table_edge_inset, box.min_y + self.table_edge_inset],
            [box.max_x - self.table_edge_inset, box.max_y - self.table_edge_inset],
        )
        approach = position - robot_position
        approach = approach / np.linalg.norm(approach)
        approach_yaw = float(np.arctan2(approach[1], approach[0]))
        hand_x, hand_y = grasp.grasp_pose.to_np()[:2, 0]
        held_box = held_object.root.collision.bounding_box_collection_in_frame(
            reference_frame=held_object.root
        ).bounding_box()
        resting_pose = Pose3Dimensional.from_xyz_rpy(
            x=float(position[0]),
            y=float(position[1]),
            z=box.max_z - held_box.min_z + self.release_height,
            yaw=approach_yaw - float(np.arctan2(hand_y, hand_x)),
            reference_frame=world.root,
        )

        def standing_pose(distance: float) -> Pose2Dimensional:
            """
            The base pose *distance* behind the resting position, facing along the approach.
            """
            x, y = position - distance * approach
            return Pose2Dimensional.from_pose(
                pose=Pose3Dimensional.from_xyz_rpy(
                    x=float(x), y=float(y), yaw=approach_yaw, reference_frame=world.root
                )
            )

        return [
            self.allow_touching(
                handled_object=held_object,
                steps=[
                    NavigateAction(
                        planar_goal_pose=standing_pose(self.standing_distance)
                    ),
                    PlaceOntoSupportAction(
                        arm=arm,
                        graspable=held_object,
                        goal_pose=resting_pose,
                        support=door,
                    ),
                ],
            ),
            ParkArmsAction(arms=[arm]),
            NavigateAction(
                planar_goal_pose=standing_pose(
                    self.standing_distance + self.backing_away_distance
                )
            ),
        ]

    def create_shelving_steps(
        self,
        *,
        held_object: IsGraspable,
        target: PlacementTarget,
        grasp: GraspCandidate,
        arm: Arm,
    ) -> list[StatechartNode | Match]:
        """
        :param held_object: The object ``arm`` holds.
        :param target: The shelf layer the object goes on, and its neighbour there.
        :param grasp: The grasp the object is held by.
        :param arm: The arm that holds the object, parked.
        :return: The steps lining up with the opening of the cupboard, reaching in with
            the torso high, setting the object down at
            :attr:`shelf_spot_depth` or beside its neighbour, and backing out.
        """
        layer = target.support
        front = self.compute_shelf_front(layer=layer)
        lining_up_pose = front.compute_standing_pose(
            distance=self.shelf_lining_up_distance
        )
        standing_pose = front.compute_standing_pose(
            distance=self.shelf_standing_distance
        )
        spot = front.moved_inward(depth=self.shelf_spot_depth - front.depth_from_middle)
        if target.neighbour is not None:
            spot = spot.moved_beside(
                neighbour=target.neighbour, spacing=self.neighbour_spacing
            )
        return [
            self.allow_touching(
                handled_object=held_object,
                steps=[
                    NavigateAction(planar_goal_pose=lining_up_pose),
                    NavigateAction(planar_goal_pose=standing_pose),
                    MoveTorsoAction(torso_state=TorsoState.HIGH),
                    PlaceOntoSupportAction(
                        arm=arm,
                        graspable=held_object,
                        goal_pose=spot.compute_resting_pose(
                            grasp=grasp, height_above_surface=self.release_height
                        ),
                        support=layer,
                    ),
                ],
            ),
            ParkArmsAction(arms=[arm]),
            NavigateAction(planar_goal_pose=lining_up_pose),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    def create_dropping_steps(
        self,
        *,
        held_object: IsGraspable,
        trash_can: TrashCan,
        grasp: GraspCandidate,
        arm: Arm,
    ) -> list[StatechartNode | Match]:
        """
        :param held_object: The object ``arm`` holds.
        :param trash_can: The trash can the object is dropped into.
        :param grasp: The grasp the object is held by.
        :param arm: The arm that holds the object, parked.
        :return: The steps standing before the trash can from the room's side and
            letting go of the object upright over the middle of its opening.
        """
        world = trash_can.root._world
        standing_pose = self.compute_reaching_pose(
            target_pose=world.transform(
                spatial_object=Pose3Dimensional.from_xyz_rpy(
                    yaw=self.trash_approach_yaw, reference_frame=trash_can.root
                ),
                target_frame=world.root,
            ),
            distance=self.standing_distance,
        )
        over_the_opening = SurfaceSpot(
            surface=trash_can.root,
            position=np.zeros(2),
            approach_direction=np.array(
                [np.cos(self.trash_approach_yaw), np.sin(self.trash_approach_yaw)]
            ),
        )
        on_the_rim = world.transform(
            spatial_object=over_the_opening.compute_resting_pose(grasp=grasp),
            target_frame=trash_can.root,
        )
        dropping_pose = world.transform(
            spatial_object=(
                HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    z=self.drop_clearance, reference_frame=trash_can.root
                )
                @ on_the_rim.to_coordinate_change()
            ).pose,
            target_frame=world.root,
        )
        return [
            self.allow_touching(
                handled_object=held_object,
                steps=[
                    NavigateAction(planar_goal_pose=standing_pose),
                    MoveTorsoAction(torso_state=TorsoState.HIGH),
                    PlaceAction(
                        arm=arm, graspable=held_object, goal_pose=dropping_pose
                    ),
                ],
            ),
            ParkArmsAction(arms=[arm]),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    @staticmethod
    def compute_shelf_front(*, layer: ShelfLayer) -> SurfaceSpot:
        """
        :param layer: A shelf layer of the cupboard.
        :return: The middle of the layer's front edge, the edge the cupboard's opening
            exposes, reached from the opening.
        """
        world = layer.root._world
        cupboard = world.get_semantic_annotation_by_name(name=KitchenFurniture.CUPBOARD)
        opening = world.transform(
            spatial_object=cupboard.hole_direction, target_frame=layer.root
        ).to_np()[:2]
        inward = -opening / np.linalg.norm(opening)
        box = layer.root.collision.bounding_box_collection_in_frame(
            reference_frame=layer.root
        ).bounding_box()
        middle = np.array([box.min_x + box.max_x, box.min_y + box.max_y]) / 2
        corners = np.array(
            [[x, y] for x in (box.min_x, box.max_x) for y in (box.min_y, box.max_y)]
        )
        front_distance = float(((corners - middle) @ inward).min())
        return SurfaceSpot(
            surface=layer.root,
            position=middle + front_distance * inward,
            approach_direction=inward,
        )

    def compute_table_spot(self, *, support: HasRootBody) -> SurfaceSpot:
        """
        :param support: The table the object is set down on.
        :return: The point of the table's top nearest to the robot,
            :attr:`table_edge_inset` in from the edge, reached from the robot.
        """
        surface = support.root
        world = surface._world
        box = surface.collision.bounding_box_collection_in_frame(
            reference_frame=surface
        ).bounding_box()
        robot_position = world.transform(
            spatial_object=self.robot.root.global_pose, target_frame=surface
        ).position.to_np()[:2]
        position = np.clip(
            robot_position,
            [box.min_x + self.table_edge_inset, box.min_y + self.table_edge_inset],
            [box.max_x - self.table_edge_inset, box.max_y - self.table_edge_inset],
        )
        approach = position - robot_position
        return SurfaceSpot(
            surface=surface,
            position=position,
            approach_direction=approach / np.linalg.norm(approach),
        )

    def allow_touching(
        self,
        *,
        handled_object: IsGraspable,
        steps: list[StatechartNode],
        kept_distances: tuple[AvoidCollisionBetweenGroups, ...] = (),
    ) -> Parallel:
        """
        :param handled_object: The object the robot handles in ``steps``.
        :param steps: The steps to run one after the other.
        :param kept_distances: How far parts of the robot stay from other bodies
            meanwhile, in place of their usual distances.
        :return: A new step running ``steps`` while the robot may touch
            ``handled_object``.
        """
        return Parallel(
            nodes=[
                Sequence(nodes=steps),
                UpdateTemporaryCollisionRules(
                    temporary_rules=[
                        AllowCollisionBetweenGroups(
                            body_group_a=list(self.robot.bodies_with_collision),
                            body_group_b=[handled_object.root],
                        ),
                        *kept_distances,
                    ]
                ),
            ]
        )

    @staticmethod
    def raise_grasp_clear_of_table(
        *, grasp: GraspCandidate, arm: Arm, table_clearance: float
    ) -> GraspCandidate:
        """
        :param grasp: A grasp of an object standing upright, in the object's frame.
        :param arm: The arm that takes the grasp.
        :param table_clearance: How far above the bottom of the object the lowest point
            of the gripper stays while it closes, in meters.
        :return: The grasp moved up, without turning, as far as needed for the gripper
            to keep ``table_clearance`` from open until its fingers touch the object.
        """
        body = grasp.graspable.root
        bottom_height = (
            body.collision.bounding_box_collection_in_frame(reference_frame=body)
            .bounding_box()
            .min_z
        )
        gripper_gap = (
            ArmManipulation.compute_lowest_height_while_closing(
                end_effector=arm.end_effector, grasp=grasp
            )
            - bottom_height
        )
        return GraspCandidate(
            graspable=grasp.graspable,
            grasp_pose=(
                HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    z=max(0.0, table_clearance - gripper_gap),
                    reference_frame=body,
                )
                @ grasp.grasp_pose.to_coordinate_change()
            ).pose,
        )

    @staticmethod
    def compute_lowest_height_while_closing(
        *,
        end_effector: EndEffector,
        grasp: GraspCandidate,
        search_steps: int = 20,
        sweep_steps: int = 15,
    ) -> float:
        """
        :param end_effector: The gripper.
        :param grasp: A grasp, in the frame of the object it takes.
        :param search_steps: How many halvings find the opening at which the fingers
            first touch the object.
        :param sweep_steps: How many openings between open and that touch are checked.
        :return: How low the gripper's lowest point comes at the grasp while its fingers
            close from open until they touch the object, along the z-axis of the
            object's frame, in meters.
        """
        world = end_effector._world
        opened = end_effector.get_joint_state_by_type(state_type=GripperState.OPEN)
        closed = end_effector.get_joint_state_by_type(state_type=GripperState.CLOSE)
        object_T_tool = end_effector.tool_frame_goal_for_grasp(
            grasp_pose=grasp.grasp_pose
        ).to_np()
        closing_direction = (
            object_T_tool[:3, :3] @ end_effector.closing_axis.to_np()[:3]
        )
        object_width = float(
            np.ptp(
                grasp.graspable.root.collision.combined_mesh.vertices
                @ closing_direction
            )
        )

        def opening(fraction: float) -> JointState:
            """
            The gripper state *fraction* of the way from open to closed.
            """
            return JointState(
                connections=opened.connections,
                target_values=[
                    open_value
                    + fraction
                    * (closed.target_value(connection=connection) - open_value)
                    for connection, open_value in opened.items()
                ],
            )

        lowest_heights = []
        with world.reset_state_context():
            low, high = 0.0, 1.0
            for _ in range(search_steps):
                middle = (low + high) / 2
                if (
                    end_effector.separation_at(joint_state=opening(middle))
                    > object_width
                ):
                    low = middle
                else:
                    high = middle
            for fraction in np.linspace(0.0, low, sweep_steps):
                opening(fraction).apply_to(world=world)
                for body in end_effector.bodies_with_collision:
                    mesh = body.collision.combined_mesh.copy()
                    mesh.apply_transform(
                        object_T_tool
                        @ world.compute_forward_kinematics_np(
                            root=end_effector.tool_frame, tip=body
                        )
                    )
                    lowest_heights.append(float(mesh.bounds[0][2]))
        return min(lowest_heights)

    @staticmethod
    def move_grasp_to_middle(*, grasp: GraspCandidate) -> GraspCandidate:
        """
        :param grasp: A grasp of an object.
        :return: The grasp moved, without turning, to the middle of the bounding box of
            the object, whose origin may lie anywhere in or under it.
        """
        body = grasp.graspable.root
        box = body.collision.bounding_box_collection_in_frame(
            reference_frame=body
        ).bounding_box()
        return GraspCandidate(
            graspable=grasp.graspable,
            grasp_pose=(
                HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    x=(box.min_x + box.max_x) / 2,
                    y=(box.min_y + box.max_y) / 2,
                    z=(box.min_z + box.max_z) / 2,
                    reference_frame=body,
                )
                @ grasp.grasp_pose.to_coordinate_change()
            ).pose,
        )

    @staticmethod
    def compute_reaching_pose(
        *, target_pose: Pose3Dimensional, distance: float
    ) -> Pose2Dimensional:
        """
        :param target_pose: What the robot reaches for, in the world frame.
        :param distance: How far the base stands behind ``target_pose``, in meters.
        :return: Where the robot's base stands on the floor, ``distance`` behind
            ``target_pose`` along its x axis and facing along that axis.
        """
        return Pose2Dimensional.from_pose(
            pose=(
                target_pose.to_coordinate_change()
                @ HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(x=-distance)
            ).pose
        )
