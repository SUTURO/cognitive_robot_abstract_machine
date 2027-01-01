"""
Actions that move a robot's base or point it at something: driving to a pose, along a
planned path or by elevator, turning on the spot for the localization, and looking or
facing at a target.
"""

from __future__ import annotations

from abc import ABC
from dataclasses import dataclass, field
from itertools import pairwise

import numpy as np

from coraplex.exceptions import NoFloorBelowRobot, NotOnASingleLevelException
from coraplex.robot_plans.actions.core.exceptions import (
    NavigationGoalOutsideFreeSpace,
    NoPathToNavigationGoal,
    SweepCountNotPositive,
    TurningAngleOutOfRange,
)
from cramph.node import StatechartNode
from coraplex.robot_plans.actions.base import (
    Action,
    GoalAction,
    ParallelAction,
    SequentialAction,
)
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction
from coraplex.robot_plans.mixins import (
    HasCameraParameter,
    HasLookTargetParameter,
    HasPlanarGoalPoseParameter,
    ReattachesBranches,
)
from cramph.composites import Parallel, PausedUntilTrue
from giskardpy.motion_statechart.tasks.drive_tasks import (
    MobileBasePoseGoal,
    DifferentialDriveBaseGoal,
    HolonomicBaseGoal,
)
from giskardpy.motion_statechart.mixins import (
    HasOrientationThresholdParameter,
    HasPositionThresholdParameter,
)
from giskardpy.motion_statechart.monitors.joint_monitors import (
    JointPositionReached,
)
from giskardpy.motion_statechart.tasks.cartesian_tasks import CartesianPosition
from giskardpy.motion_statechart.tasks.pointing import Pointing
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.exceptions import MissingMovableJointError
from semantic_digital_twin.reasoning.predicates import InsideOf
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Level,
    Elevator,
    Floor,
)
from krrood.symbolic_math.symbolic_math import Scalar
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Point3Dimensional,
    Pose3Dimensional,
    Vector3Dimensional,
)
from krrood_spatial_math.spatial_types_2_dimensional import (
    Point2Dimensional,
    Pose2Dimensional,
)
from semantic_digital_twin.world_description.geometry import VolumetricBoundingBox
from semantic_digital_twin.world_description.kinematic_chain import KinematicChain
from semantic_digital_twin.world_description.world_entity import (
    KinematicStructureEntity,
)
from semantic_digital_twin.world_description.graph_of_convex_sets.adjoining import (
    AdjoiningFreeSpaces,
    PlaceInFreeSpace,
    express_planar_point,
)

# %% driving the base


@dataclass(eq=False, repr=False, kw_only=True)
class DrivesBase(
    Action, HasPositionThresholdParameter, HasOrientationThresholdParameter, ABC
):
    """
    Base class for the actions that move the robot's base to a pose.
    """

    position_threshold: float = DifferentialDriveBaseGoal.position_threshold
    """
    How far the base may be from the position of a pose it drives to, in meters, to
    count as arrived.
    """

    orientation_threshold: float = DifferentialDriveBaseGoal.orientation_threshold
    """
    How far the base may be turned from the orientation of a pose it drives to, in
    radians, to count as arrived.
    """

    base_goal_type: type[MobileBasePoseGoal] = field(
        default=HolonomicBaseGoal, init=False
    )
    """
    The kind of node putting the base at the poses this action drives it to, as set by
    the plan transformations configuring the action.
    """


@dataclass(eq=False, repr=False, kw_only=True)
class NavigateAction(DrivesBase, GoalAction, HasPlanarGoalPoseParameter):
    """
    Navigates the Robot to a position.
    """

    def create_goal(self) -> StatechartNode:
        return self.base_goal_type.moving_base_of(
            robot=self.robot,
            goal_pose=self.robot.mobile_base.pose_facing(heading=self.planar_goal_pose),
            position_threshold=self.position_threshold,
            orientation_threshold=self.orientation_threshold,
        )


@dataclass(eq=False, repr=False, kw_only=True)
class LookAtAction(ParallelAction, HasLookTargetParameter, HasCameraParameter):
    """
    Lets the robot look at a position, following it while the look runs when it is given
    relative to a body that moves.
    """

    def create_steps(self) -> list[StatechartNode]:
        return [
            self._point_camera(root=self.robot.get_torso().root),
            *self.keep_base_still(),
        ]

    def _point_camera(self, *, root: KinematicStructureEntity) -> Pointing:
        """
        :param root: The entity the camera is moved relative to, which has to stand still
            in the world while the look runs.
        :return: The task pointing the camera at :attr:`look_target`.
        """
        camera = self.pointed_camera(robot=self.robot)
        target_frame = self.look_target.reference_frame or self.world.root
        world_T_target_frame = self.world.compose_forward_kinematics_expression(
            root=self.world.root, tip=target_frame
        )
        world_T_target_frame.reference_frame = self.world.root
        world_T_target_frame.child_frame = target_frame
        return Pointing(
            kinematic_chain=KinematicChain(root=root, tip=camera.root),
            goal_point=world_T_target_frame @ self.look_target.position,
            pointing_axis=camera.viewing_direction,
        )


@dataclass(eq=False, repr=False, kw_only=True)
class LookAtWhileDrivingAction(LookAtAction):
    """
    Lets the robot look at a position and keep looking at it while its base drives, until
    its owner ends the look.
    """

    @property
    def inherent_success_condition(self) -> Scalar:
        """
        Differs from :attr:`ParallelAction.inherent_success_condition` in leaving the
        end to the owner, since a look that ended would lose the target as the base
        drives on.
        """
        return Scalar.const_false()

    def create_steps(self) -> list[StatechartNode]:
        """
        Differs from :meth:`LookAtAction.create_steps` in moving the camera relative to
        the world root and leaving the base free to drive.
        """
        return [self._point_camera(root=self.world.root)]


@dataclass(eq=False, repr=False, kw_only=True)
class GetReadyToDriveAction(ParallelAction, HasCameraParameter):
    """
    Lowers the torso of the robot and looks straight ahead of its base, the way the
    robot is about to drive.
    """

    look_distance: float = 10.0
    """
    How far ahead of the base the robot looks, in meters.
    """

    def create_steps(self) -> list[StatechartNode]:
        camera = self.pointed_camera(robot=self.robot)
        camera_height = self.world.compute_forward_kinematics_np(
            root=self.robot.root, tip=camera.root
        )[2, 3]
        robot_T_base = self.world.compute_forward_kinematics_np(
            root=self.robot.root, tip=self.robot.mobile_base.root
        )
        forward = (
            robot_T_base[:3, :3]
            @ self.robot.mobile_base.forward_axis.to_np()[:3].flatten()
        )
        look_position = robot_T_base[:3, 3] + forward * self.look_distance
        look_ahead = LookAtAction(
            look_target=Pose3Dimensional.from_xyz_rpy(
                x=float(look_position[0]),
                y=float(look_position[1]),
                z=float(camera_height),
                reference_frame=self.robot.root,
            ),
            camera=self.camera,
        )
        return [MoveTorsoAction(torso_state=TorsoState.LOW), look_ahead]


@dataclass(eq=False, repr=False, kw_only=True)
class FaceAtAction(ParallelAction, HasLookTargetParameter):
    """
    Turns the robot's base on the spot until its front faces a target, of which only
    the horizontal position matters.

    The base keeps the position it has when the action starts, so the turn is towards
    the target from wherever an earlier action left it.
    """

    def create_steps(self) -> list[StatechartNode]:
        return [
            Pointing(
                kinematic_chain=KinematicChain(
                    root=self.world.root, tip=self.robot.root
                ),
                goal_point=self._target_at_base_height(),
                pointing_axis=Vector3Dimensional(
                    *self.robot.mobile_base.forward_axis.to_np()[:3],
                    reference_frame=self.robot.root,
                ),
            ),
            CartesianPosition(
                kinematic_chain=KinematicChain(
                    root=self.world.root, tip=self.robot.root
                ),
                goal_point=Point3Dimensional(reference_frame=self.robot.root),
            ),
        ]

    def _target_at_base_height(self) -> Point3Dimensional:
        """
        :return: :attr:`look_target` moved vertically to the height of the base, which can
            only turn about the vertical and so can only point level.
        """
        root_P_target = self.world.transform(
            spatial_object=self.look_target, target_frame=self.world.root
        ).position
        root_P_target.z = self.robot.root.global_pose.z
        return root_P_target


@dataclass(eq=False, repr=False, kw_only=True)
class PathPlanningNavigateAction(
    DrivesBase, SequentialAction, HasPlanarGoalPoseParameter
):
    """
    Navigates the robot to a pose around the known furniture and walls, through the
    free space of the floors of its storey, so also into rooms other than its own.

    .. note:: Obstacles added during navigation are not avoided.
    """

    start: Pose2Dimensional | None = None
    """
    Where the robot's base stands when this drive begins, such as the target of the
    drive before it, or None for where it stands when the action is expanded.
    """

    obstacle_clearance: float = 0.0
    """
    How much further than its radius the base keeps away from obstacles, in m, so that
    parts reaching out past the base, such as a parked arm, pass them too.
    """

    floor_top_tolerance: float = 0.01
    """
    How far the top of a floor may lie above the robot's base, in m, for the robot to
    still stand on it, and how far apart the tops of two floors of one storey may lie.
    """

    def create_steps(self) -> list[StatechartNode]:
        return [
            self.base_goal_type.moving_base_of(
                robot=self.robot,
                goal_pose=waypoint.pose,
                position_threshold=self.position_threshold,
                orientation_threshold=self.orientation_threshold,
            )
            for waypoint in self._path()
        ]

    @property
    def _start_position(self) -> Point2Dimensional:
        """
        :return: Where on the floor the robot begins to drive, see :attr:`start`.
        """
        if self.start is None:
            return Point2Dimensional.from_pose(pose=self.robot.root.global_pose)
        return express_planar_point(
            world=self.world, point=self.start.position, target_frame=self.world.root
        )

    @property
    def _floor(self) -> Floor:
        """
        The floor the robot stands on at :attr:`start`, where the path begins.

        A world with several storeys puts more than one floor below the robot; the one
        it stands on is the topmost of those it stands within the footprint of.

        :raises NoFloorBelowRobot: If the robot stands over no annotated floor.
        :return: The floor the robot drives on first.
        """
        floors_below = [
            floor
            for floor in self.world.get_semantic_annotations_by_type(
                semantic_annotation_type=Floor
            )
            if self._stands_on(floor=floor)
        ]
        if not floors_below:
            raise NoFloorBelowRobot(robot=self.robot)
        return max(floors_below, key=lambda floor: self._extent_of(floor=floor).max_z)

    def _extent_of(self, *, floor: Floor) -> VolumetricBoundingBox:
        """
        :param floor: The floor to measure.
        :return: The floor's bounding box in the world's root frame.
        """
        return floor.bounding_box_collection_at_origin(
            origin=HomogeneousTransformationMatrix3Dimensional(
                reference_frame=self.world.root
            )
        ).bounding_box()

    def _stands_on(self, *, floor: Floor) -> bool:
        """
        :param floor: The floor to test.
        :return: Whether the robot's base, at :attr:`start`, rests within this floor's
            footprint and no more than :attr:`floor_top_tolerance` below its top.
        """
        return self._footprint_contains(
            floor=floor, position=self._start_position
        ) and self._extent_of(floor=floor).max_z <= (
            float(self.robot.root.global_pose.z) + self.floor_top_tolerance
        )

    def _footprint_contains(self, *, floor: Floor, position: Point2Dimensional) -> bool:
        """
        :param floor: The floor to test.
        :param position: The position to test, in the world's root frame.
        :return: Whether the position lies within the floor's footprint.
        """
        extent = self._extent_of(floor=floor)
        return (
            extent.min_x <= float(position.x) <= extent.max_x
            and extent.min_y <= float(position.y) <= extent.max_y
        )

    def _floors_level_with(self, *, floor: Floor) -> list[Floor]:
        """
        :param floor: The floor whose storey is wanted.
        :return: The floors whose tops lie within :attr:`floor_top_tolerance` of the top
            of *floor*, *floor* included.
        """
        floor_top = self._extent_of(floor=floor).max_z
        return [
            other
            for other in self.world.get_semantic_annotations_by_type(
                semantic_annotation_type=Floor
            )
            if abs(self._extent_of(floor=other).max_z - floor_top)
            <= self.floor_top_tolerance
        ]

    def _path(self) -> list[Pose2Dimensional]:
        """
        The poses the robot drives to, one per leg of the path.

        Each pose faces the waypoint after it, so no leg begins by turning. The first
        waypoint is left out, and the last pose is the requested target.

        .. note::
            The orientation aims the base's x-axis, which is the axis a drive travels
            along, rather than the base's
            :attr:`~semantic_digital_twin.robots.robot_parts.MobileBase.forward_axis`.
            The two differ on a base whose front is not its direction of travel, and it
            is travel that these orientations exist to line up.

        :return: The poses to drive to, in order.
        """
        waypoints = self._waypoints()
        poses = []
        for waypoint, next_waypoint in zip(waypoints[1:], waypoints[2:]):
            next_position = express_planar_point(
                world=self.world,
                point=next_waypoint,
                target_frame=waypoint.reference_frame,
            )
            poses.append(
                Pose2Dimensional(
                    waypoint,
                    yaw=np.arctan2(
                        float(next_position.y - waypoint.y),
                        float(next_position.x - waypoint.x),
                    ),
                )
            )
        return poses + [self.planar_goal_pose]

    def _waypoints(self) -> list[Point2Dimensional]:
        """
        The points the robot travels through to get from :attr:`start` to the target.

        A start or a target closer to an obstacle than :attr:`obstacle_clearance` is
        left or reached straight from the nearest point that keeps the clearance.

        :return: The path, beginning at :attr:`start` and ending at the target's
            position, each waypoint in the frame of the free space above the floor it
            lies on.
        :raises NavigationGoalOutsideFreeSpace: If the bare base cannot stand at the
            target.
        :raises NoPathToNavigationGoal: If no path leads to the target, or the bare base
            does not fit along the straight way to or from the clearance.
        """
        start_floor = self._floor
        target_position = express_planar_point(
            world=self.world,
            point=self.planar_goal_pose.position,
            target_frame=self.world.root,
        )
        level_floors = self._floors_level_with(floor=start_floor)
        # The start floor comes first, so a target on it is planned to on it alone, even
        # where another floor of the storey, such as the one below a mat, holds it too.
        target_floor = next(
            (
                floor
                for floor in [start_floor, *level_floors]
                if self._footprint_contains(floor=floor, position=target_position)
            ),
            start_floor,
        )
        floors = [start_floor] if target_floor is start_floor else level_floors
        free_spaces = [
            floor.navigable_space(robot=self.robot, margin=self.obstacle_clearance)
            for floor in floors
        ]
        start_free_space = free_spaces[floors.index(start_floor)]
        goal_free_space = free_spaces[floors.index(target_floor)]
        target_in_free_space = express_planar_point(
            world=self.world,
            point=target_position,
            target_frame=goal_free_space.search_space.reference_frame,
        )
        ends_in_free_space = goal_free_space.is_free(point=target_in_free_space)
        if not ends_in_free_space and not self._base_fits_at(
            floor=target_floor, position=target_position
        ):
            raise NavigationGoalOutsideFreeSpace(goal=self.planar_goal_pose)
        path_goal = (
            target_position
            if ends_in_free_space
            else goal_free_space.nearest_free_point(point=target_position)
        )
        start_position = self._start_position
        starts_in_free_space = start_free_space.is_free(
            point=express_planar_point(
                world=self.world,
                point=start_position,
                target_frame=start_free_space.search_space.reference_frame,
            )
        )
        path_start = (
            start_position
            if starts_in_free_space
            else start_free_space.nearest_free_point(point=start_position)
        )
        path = AdjoiningFreeSpaces(
            world=self.world, free_spaces=free_spaces
        ).path_from_to(
            start=PlaceInFreeSpace(free_space=start_free_space, position=path_start),
            goal=PlaceInFreeSpace(free_space=goal_free_space, position=path_goal),
        )
        if path is None:
            raise NoPathToNavigationGoal(goal=self.planar_goal_pose)
        leaves_clear_of_obstacles = starts_in_free_space or self._base_fits_between(
            floor=start_floor, position=start_position, clear_position=path_start
        )
        arrives_clear_of_obstacles = ends_in_free_space or self._base_fits_between(
            floor=target_floor, position=target_position, clear_position=path_goal
        )
        if not (leaves_clear_of_obstacles and arrives_clear_of_obstacles):
            raise NoPathToNavigationGoal(goal=self.planar_goal_pose)
        leaving = [] if starts_in_free_space else [start_position]
        arriving = [] if ends_in_free_space else [target_position]
        return [*leaving, *path, *arriving]

    def _base_fits_between(
        self,
        *,
        floor: Floor,
        position: Point2Dimensional,
        clear_position: Point2Dimensional,
    ) -> bool:
        """
        :param floor: The floor both points lie on.
        :param position: Where the drive starts or ends.
        :param clear_position: The point nearest ``position`` that keeps
            :attr:`obstacle_clearance`.
        :return: Whether the bare base fits all along the straight line between both,
            apart from where it already stands too close to an obstacle to fit.
        """
        free_space = floor.navigable_space(robot=self.robot, margin=0.0)
        return free_space.is_straight_line_free(
            start=free_space.nearest_free_point(point=position), end=clear_position
        )

    def _base_fits_at(self, *, floor: Floor, position: Point2Dimensional) -> bool:
        """
        :param floor: The floor ``position`` lies on.
        :param position: A point in the world's root frame.
        :return: Whether the bare base, without :attr:`obstacle_clearance`, can stand at
            ``position``.
        """
        free_space = floor.navigable_space(robot=self.robot, margin=0.0)
        return free_space.is_free(
            point=express_planar_point(
                world=self.world,
                point=position,
                target_frame=free_space.search_space.reference_frame,
            )
        )


@dataclass(eq=False, repr=False, kw_only=True)
class ElevatorNavigation(ReattachesBranches, SequentialAction):
    """
    Navigates a robot to another level of a building using an elevator, the robot drives
    in the elevator and waits there until the doors open again and the elevator is at
    the right level.
    """

    elevator: Elevator
    """
    Elevator the robot rides.
    """

    target_floor: Level
    """
    Level of the building the robot should end up on.
    """

    exit_clearance: float = 0.5
    """
    Distance the robot keeps from the elevator's opening after driving out, on top of
    half the cabin's depth.
    """

    arrival_threshold: float = 0.01
    """
    Position error within which the elevator's drive and doors count as having arrived.
    """

    def create_steps(self) -> list[StatechartNode]:
        return [
            NavigateAction(planar_goal_pose=self._pose_infront_of_elevator),
            PausedUntilTrue(
                monitor=self._elevator_open_at_floor(target_floor=self._current_floor),
                monitored_node=NavigateAction(
                    planar_goal_pose=Pose2Dimensional(
                        reference_frame=self.elevator.root
                    )
                ),
            ),
            *self.reattach(branch_root=self.robot.root, new_parent=self.elevator.root),
            PausedUntilTrue(
                monitor=self._elevator_open_at_floor(target_floor=self.target_floor),
                monitored_node=NavigateAction(
                    planar_goal_pose=self._pose_infront_of_elevator
                ),
            ),
            *self.reattach(branch_root=self.robot.root, new_parent=self.world.root),
        ]

    @property
    def _current_floor(self) -> Level:
        """
        Finds the floor the robot is currently on, based on its position in the world.

        Raises :class:`WrongLevelException` if the robot is not on any floor or on
        multiple floors at once.
        :return: The semantic annotation for the floor
        """
        current_floor = [
            floor
            for floor in self.world.get_semantic_annotations_by_type(
                semantic_annotation_type=Level
            )
            if InsideOf(body=self.robot.bodies_with_collision[0], other=floor.root)()
            > 0.9
        ]
        if len(current_floor) == 0:
            raise NotOnASingleLevelException(
                message="Robot is not on any recognized floor."
            )
        if len(current_floor) > 1:
            raise NotOnASingleLevelException(
                message="Robot is on multiple floors at once."
            )
        return current_floor[0]

    @property
    def _pose_infront_of_elevator(self) -> Pose2Dimensional:
        """
        Where the robot stands in front of the cabin's opening.
        """
        return Pose2Dimensional.from_xy_yaw(
            x=self.elevator.hole_direction[0]
            * (self.elevator.scale.x / 2 + self.exit_clearance),
            reference_frame=self.elevator.root,
        )

    def _elevator_open_at_floor(self, *, target_floor: Level) -> Parallel:
        """
        Observes True once the cabin serves :attr:`target_floor` with its doors open.
        """
        nodes = []
        for door in self.elevator.doors:
            if door.movable_joint is None:
                raise MissingMovableJointError(semantic_annotation=door)
            nodes.append(
                JointPositionReached(
                    connection=door.movable_joint,
                    position=door.movable_joint.dof.limits.upper.position,
                    threshold=self.arrival_threshold,
                    name=f"{door.name}Open",
                )
            )
        if self.elevator.movable_joint is None:
            raise MissingMovableJointError(semantic_annotation=self.elevator)
        nodes.append(
            JointPositionReached(
                connection=self.elevator.movable_joint,
                position=self.elevator.drive_position_for_floor(floor=target_floor),
                threshold=self.arrival_threshold,
                name="ElevatorAtTargetFloor",
            )
        )
        return Parallel(
            nodes=nodes,
            name="ElevatorOpenAtTargetFloor",
        )


# %% turning on the spot for the localization


@dataclass(eq=False, repr=False, kw_only=True)
class LocalizeAction(DrivesBase, SequentialAction):
    """
    Sweeps the robot's base on the spot from its left to its right
    :attr:`sweep_count` times, then turns it back to the heading it started from, so a
    localization matching range scans against a map, such as AMCL, sees the
    surroundings from more than one heading.
    """

    position_threshold: float = 0.1
    """
    How far the base may be from the position each turn ends at, in meters, to count as
    arrived.
    """

    orientation_threshold: float = 0.1
    """
    How far the base may be turned from the heading each turn ends at, in radians, to
    count as arrived.
    """

    turning_angle: float = 0.3
    """
    How far the base turns to each side of the heading it starts from, in radians.
    """

    sweep_count: int = 1
    """
    How often the base sweeps from its left to its right.
    """

    @property
    def turns(self) -> list[float]:
        """
        :return: The angles the base turns by, one after another, in radians, each
            relative to the heading the base has as that turn begins: to its left, from
            side to side, and back to the heading it started from.
        """
        sides = [self.turning_angle, -self.turning_angle] * self.sweep_count
        headings = [0.0, *sides, 0.0]
        return [end - start for start, end in pairwise(headings)]

    def create_steps(self) -> list[StatechartNode]:
        """
        :raises TurningAngleOutOfRange: If :attr:`turning_angle` is not above zero and
            below a quarter turn.
        :raises SweepCountNotPositive: If :attr:`sweep_count` is below one.
        """
        if not 0 < self.turning_angle < np.pi / 2:
            raise TurningAngleOutOfRange(turning_angle=self.turning_angle)
        if self.sweep_count < 1:
            raise SweepCountNotPositive(sweep_count=self.sweep_count)
        return [
            self.base_goal_type.moving_base_of(
                robot=self.robot,
                goal_pose=Pose3Dimensional.from_xyz_rpy(
                    yaw=turn, reference_frame=self.robot.root
                ),
                position_threshold=self.position_threshold,
                orientation_threshold=self.orientation_threshold,
            )
            for turn in self.turns
        ]
