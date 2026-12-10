"""
Actions that look around for an object until they detect it.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from typing_extensions import Callable, Self

from coraplex.datastructures.enums import DetectionTechnique
from coraplex.locations.base import Location
from coraplex.robot_plans.actions.composite.exceptions import NoFreeSpotInFrontOfPerson
from coraplex.perception import RoboKudoQuery, RoboKudoQueryTask
from coraplex.locations.locations import (
    ClearViewLocation,
    CloseVisibilityLocation,
    LocationFilter,
    NavigableLocation,
    VisibilityLocation,
)
from coraplex.robot_plans.actions.base import SequentialAction
from coraplex.robot_plans.actions.core.misc import DetectAction
from coraplex.robot_plans.actions.core.navigation import (
    DrivesBase,
    FaceAtAction,
    GetReadyToDriveAction,
    LookAtAction,
    NavigateAction,
    PathPlanningNavigateAction,
)
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction
from coraplex.robot_plans.mixins import HasCameraParameter, HasPlanarGoalPoseParameter
from cramph.composites import TryInOrder
from cramph.context import StatechartContext
from cramph.data_types import LifeCycleValue
from cramph.node import StatechartNode
from krrood.entity_query_language.factories import a, entity, variable
from krrood.entity_query_language.query.match import Match
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Point3,
    Pose,
    Pose2D,
    Vector3,
)
from semantic_digital_twin.robots.robot_parts import Camera
from semantic_digital_twin.reasoning.predicates import (
    OverFloorPlan,
    compute_euclidean_planar_distance,
)
from semantic_digital_twin.semantic_annotations.mixins import (
    HasCaseAsRootBody,
    HasSupportingSurface,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Floor,
    Furniture,
    Human,
    Room,
)
from semantic_digital_twin.world_description.geometry import VolumetricBoundingBox
from semantic_digital_twin.world_description.world_entity import SemanticAnnotation

# %% looking for an object at one place


@dataclass(eq=False, repr=False, kw_only=True)
class LookAtAndDetectAction(SequentialAction):
    """
    Looks at a place, then detects an object while looking there.
    """

    look_at: LookAtAction
    """
    The look at the place.
    """

    detect: DetectAction
    """
    The detection once the robot looks at the place.
    """

    def create_steps(self) -> list[StatechartNode]:
        return [self.look_at, self.detect]


# %% searching for an object


@dataclass(eq=False, repr=False, kw_only=True)
class SearchAction(SequentialAction):
    """
    Searches for an object: drives to where it may be seen from, then tries its looks in
    turn until one detects the object.

    The action fails if none does.
    """

    navigate: NavigateAction
    """
    The drive to where the robot looks from.
    """

    looks: list[LookAtAndDetectAction]
    """
    The looks tried in turn, until one detects the object.
    """

    @classmethod
    def looking_around(
        cls,
        target_location: Pose,
        object_semantic_annotation: type[SemanticAnnotation],
        context: StatechartContext,
        cross_arm_length: float = 0.5,
        detection_margin: float = 0.5,
    ) -> Self:
        """
        A search driving to a pose `target_location` is visible from, looking at
        `target_location` and then at the ends of a cross around it along the x- and
        y-axes of its reference frame.

        :param target_location: Where to look for the object.
        :param object_semantic_annotation: The type of the object searched for.
        :param context: The context of the plan the search runs in, whose robot performs
            it.
        :param cross_arm_length: How far from `target_location` the ends of the cross
            lie.
        :param detection_margin: How far beyond the places looked at an object may lie
            and still be detected.
        :return: The search, with the standing pose left open.
        """
        reference_frame = target_location.reference_frame
        half_extent = cross_arm_length + detection_margin
        detection_box = VolumetricBoundingBox(
            origin=HomogeneousTransformationMatrix.from_point_rotation_matrix(
                point=target_location.position, reference_frame=reference_frame
            ),
            min_x=-half_extent,
            min_y=-half_extent,
            min_z=-half_extent,
            max_x=half_extent,
            max_y=half_extent,
            max_z=half_extent,
        )
        cross = [
            (0, 0),
            (cross_arm_length, 0),
            (-cross_arm_length, 0),
            (0, cross_arm_length),
            (0, -cross_arm_length),
        ]
        return cls(
            navigate=a(NavigateAction)(
                planar_goal_pose=variable(
                    Pose2D,
                    domain=VisibilityLocation(
                        target_pose=target_location, context=context
                    ),
                )
            ),
            looks=[
                LookAtAndDetectAction(
                    look_at=LookAtAction(
                        look_target=Pose.from_xyz_rpy(
                            target_location.x + x_offset,
                            target_location.y + y_offset,
                            target_location.z,
                            reference_frame=reference_frame,
                        )
                    ),
                    detect=DetectAction(
                        technique=DetectionTechnique.TYPES,
                        object_sem_annotation=object_semantic_annotation,
                        detection_box=detection_box,
                    ),
                )
                for x_offset, y_offset in cross
            ],
        )

    def create_steps(self) -> list[StatechartNode]:
        return [self.navigate, TryInOrder(nodes=list(self.looks))]


# %% looking again from another direction


@dataclass(kw_only=True)
class DifferentDirectionLocation(LocationFilter):
    """
    Poses at least :attr:`minimum_angle` around the target from the last standing
    position of an earlier action.

    Includes every pose if that action did not drive.
    """

    target: Point3
    """
    The point looked at from both places.
    """

    earlier_action: StatechartNode
    """
    The action whose last standing place the poses keep away from.
    """

    minimum_angle: float = np.pi / 2
    """
    The smallest angle around :attr:`target`, in radians, between a pose offered and
    where the base stood in the earlier action.
    """

    def build_candidate_test(self) -> Callable[[Pose2D], bool]:
        earlier_position = self._earlier_standing_position()
        if earlier_position is None:
            return lambda candidate: True
        target = self.target.to_np()[:2]
        earlier_direction = earlier_position - target

        def is_in_another_direction(candidate: Pose2D) -> bool:
            """
            :param candidate: A pose of :attr:`location`.
            :return: Whether it stands at least :attr:`minimum_angle` around the target
                from the earlier standing position.
            """
            direction = candidate.position.to_np()[:2] - target
            cosine = np.dot(direction, earlier_direction) / (
                np.linalg.norm(direction) * np.linalg.norm(earlier_direction)
            )
            return np.arccos(np.clip(cosine, -1.0, 1.0)) >= self.minimum_angle

        return is_in_another_direction

    def _earlier_standing_position(self) -> np.ndarray | None:
        """
        :return: Where on the floor the base last drove to in the earlier action, None
            before it drove anywhere in it.
        """
        drives = [
            node
            for node in self.earlier_action.descendants
            if isinstance(node, DrivesBase)
            and isinstance(node, HasPlanarGoalPoseParameter)
            and node.life_cycle_state == LifeCycleValue.SUCCEEDED
        ]
        if not drives:
            return None
        return drives[-1].planar_goal_pose.position.to_np()[:2]


# %% searching a surface


@dataclass(eq=False, repr=False, kw_only=True)
class SearchSurfaceAction(SequentialAction, HasCameraParameter):
    """
    Searches a surface for an object and updates its position when detected.

    Fails if the object is not detected.
    """

    object_type: type[SemanticAnnotation]
    """
    The type of the object searched for.
    """

    surface: HasSupportingSurface
    """
    The surface whose top is searched.
    """

    floors: list[Floor]
    """
    The floors the base may stand on.
    """

    earlier_action: StatechartNode | None = None
    """
    An earlier action to look at the top from another direction than, None to look from
    close by.
    """

    look_height: float = 0.1
    """
    How far above the top of the surface the robot looks, in meters.
    """

    detection_height: float = 0.5
    """
    How far above the top of the surface an object is detected, in meters.
    """

    detection_margin: float = 0.05
    """
    How far beside or below the top of the surface an object may seem to lie and still
    be detected, in meters.
    """

    obstacle_clearance: float = PathPlanningNavigateAction.obstacle_clearance
    """
    How much further than its radius the base keeps away from obstacles, in meters.
    """

    looks: list[LookAtAndDetectAction] = field(init=False, default_factory=list)
    """
    The looks tried in turn once the robot stands, empty before the action is expanded.
    """

    @property
    def top_box(self) -> VolumetricBoundingBox:
        """
        :return: The box around the top of :attr:`surface` in the frame of the world,
            around its supporting surface if it has one, such as the seat of a sofa.
        """
        top = (
            self.surface.root.collision
            if self.surface.supporting_surface is None
            else self.surface.supporting_surface.area
        )
        return top.as_bounding_box_collection_in_frame(self.world.root).bounding_box()

    @property
    def target_above_the_middle(self) -> Pose:
        """
        :return: The place :attr:`look_height` above the middle of :attr:`top_box` that
            the robot is to see from where it stands.
        """
        top = self.top_box
        return Pose.from_xyz_rpy(
            float(top.center.x),
            float(top.center.y),
            top.max_z + self.look_height,
            reference_frame=self.world.root,
        )

    @property
    def detection_box(self) -> VolumetricBoundingBox:
        """
        :return: The region an object is detected in, from :attr:`detection_margin`
            below the top of :attr:`top_box` up to :attr:`detection_height` above it.
        """
        top = self.top_box
        return VolumetricBoundingBox(
            origin=HomogeneousTransformationMatrix(reference_frame=self.world.root),
            min_x=top.min_x - self.detection_margin,
            min_y=top.min_y - self.detection_margin,
            min_z=top.max_z - self.detection_margin,
            max_x=top.max_x + self.detection_margin,
            max_y=top.max_y + self.detection_margin,
            max_z=top.max_z + self.detection_height,
        )

    def create_steps(self) -> list[StatechartNode]:
        camera = self.pointed_camera(robot=self.robot)
        self.looks = self._looks(camera=camera)
        torso_move = MoveTorsoAction.from_body_height(
            robot=self.robot,
            body=camera.root,
            height=float(self.target_above_the_middle.z),
        )
        return [
            GetReadyToDriveAction(camera=camera),
            self._drive_to_a_clear_view(camera=camera, torso_move=torso_move),
            torso_move,
            TryInOrder(nodes=list(self.looks)),
        ]

    def _looks(self, *, camera: Camera) -> list[LookAtAndDetectAction]:
        """
        :param camera: The camera the robot looks with.
        :return: A look at each place of :meth:`_look_targets`, each followed by a
            detection in :attr:`detection_box`.
        """
        detection_box = self.detection_box
        return [
            LookAtAndDetectAction(
                look_at=LookAtAction(look_target=look_target, camera=camera),
                detect=DetectAction(
                    technique=DetectionTechnique.TYPES,
                    object_sem_annotation=self.object_type,
                    detection_box=detection_box,
                    camera=camera,
                    accept_first_if_multiple=True,
                    trust_detected_orientation=False,
                ),
            )
            for look_target in self._look_targets(camera=camera)
        ]

    def _drive_to_a_clear_view(
        self, *, camera: Camera, torso_move: MoveTorsoAction
    ) -> StatechartNode:
        """
        :param camera: The camera the robot looks with.
        :param torso_move: The torso move made once the robot stands.
        :return: The drive to a pose of :meth:`_standing_poses` from which the camera,
            after the torso move, sees the place of each of :attr:`looks`.
        """
        return a(PathPlanningNavigateAction)(
            planar_goal_pose=variable(
                Pose2D,
                domain=ClearViewLocation(
                    location=self._standing_poses(target=self.target_above_the_middle),
                    context=self.context,
                    camera=camera,
                    joint_state=self.robot.get_torso().get_joint_state_by_type(
                        torso_move.torso_state
                    ),
                    targets=[look.look_at.look_target.position for look in self.looks],
                    viewed_region=self.detection_box,
                ),
            ),
            obstacle_clearance=self.obstacle_clearance,
        )

    def _standing_poses(self, *, target: Pose) -> Location:
        """
        :param target: The place the robot looks at.
        :return: The poses on :attr:`floors` from which the target is seen: from another
            direction than in :attr:`earlier_action` if given, otherwise preferring to
            stand as far off as the robot's first arm grasps from.
        """
        on_the_floor = NavigableLocation(
            location=(
                CloseVisibilityLocation(
                    target_pose=target, context=self.context, arm=self.robot.all_arms[0]
                )
                if self.earlier_action is None
                else VisibilityLocation(target_pose=target, context=self.context)
            ),
            context=self.context,
            floors=self.floors,
            obstacle_clearance=self.obstacle_clearance,
        )
        if self.earlier_action is None:
            return on_the_floor
        return DifferentDirectionLocation(
            location=on_the_floor,
            target=target.position,
            earlier_action=self.earlier_action,
        )

    def _look_targets(self, *, camera: Camera) -> list[Pose]:
        """
        :param camera: The camera the robot looks with.
        :return: The places above the middle line along the longer side of
            :attr:`top_box` that the robot looks at, as many as the camera needs to take
            in each corner from as close as the base gets in front of the middle of
            that side.
        """
        top = self.top_box
        camera_angle = camera.field_of_view.horizontal_angle
        stand_off = float(self.robot.mobile_base.base_radius) + self.obstacle_clearance
        lower = np.array([top.min_x, top.min_y])
        upper = np.array([top.max_x, top.max_y])
        along = int(np.argmax(upper - lower))
        half_length, half_depth = (upper - lower)[[along, 1 - along]] / 2
        widest = np.arctan2(half_length, stand_off)
        count = max(1, int(np.ceil(2 * widest / camera_angle)))
        outermost = max(widest - camera_angle / 2, 0.0)
        look_targets = []
        for angle in np.linspace(-outermost, outermost, count):
            position = (lower + upper) / 2
            position[along] += (stand_off + half_depth) * np.tan(angle)
            look_targets.append(
                Pose.from_xyz_rpy(
                    float(position[0]),
                    float(position[1]),
                    top.max_z + self.look_height,
                    reference_frame=self.world.root,
                )
            )
        return look_targets


# %% searching a room


@dataclass(eq=False, repr=False, kw_only=True)
class SearchRoomAction(SequentialAction, HasCameraParameter):
    """
    Searches the open surfaces of a room for an object.

    Searches each surface again from another direction if the first pass fails. Fails if
    neither pass detects it.
    """

    object_type: type[SemanticAnnotation]
    """
    The type of the object searched for.
    """

    room: Room
    """
    The room searched.
    """

    obstacle_clearance: float = PathPlanningNavigateAction.obstacle_clearance
    """
    How much further than its radius the base keeps away from obstacles on its way to
    and where it stands at each surface, in meters.
    """

    search_of_surface: dict[HasSupportingSurface, SearchSurfaceAction] = field(
        init=False, default_factory=dict
    )
    """
    The search of each open surface of :attr:`room` from close by, in the order they are
    tried, empty before the action is expanded.
    """

    search_from_another_direction_of_surface: dict[
        HasSupportingSurface, SearchSurfaceAction
    ] = field(init=False, default_factory=dict)
    """
    The search of each open surface of :attr:`room` from another direction than its
    search in :attr:`search_of_surface`, in the order they are tried once all of those
    failed, empty before the action is expanded.
    """

    @property
    def found_surface(self) -> HasSupportingSurface | None:
        """
        :return: The surface the object was detected on, None while it was detected on
            none.
        """
        return next(
            (
                surface
                for searches in (
                    self.search_of_surface,
                    self.search_from_another_direction_of_surface,
                )
                for surface, search in searches.items()
                if search.life_cycle_state == LifeCycleValue.SUCCEEDED
            ),
            None,
        )

    def create_steps(self) -> list[StatechartNode]:
        surfaces = self._open_surfaces()
        self.search_of_surface = {
            surface: SearchSurfaceAction(
                object_type=self.object_type,
                surface=surface,
                floors=[self.room.floor],
                camera=self.camera,
                obstacle_clearance=self.obstacle_clearance,
            )
            for surface in surfaces
        }
        self.search_from_another_direction_of_surface = {
            surface: SearchSurfaceAction(
                object_type=self.object_type,
                surface=surface,
                floors=[self.room.floor],
                camera=self.camera,
                obstacle_clearance=self.obstacle_clearance,
                earlier_action=self.search_of_surface[surface],
            )
            for surface in reversed(surfaces)
        }
        return [
            TryInOrder(
                nodes=[
                    *self.search_of_surface.values(),
                    *self.search_from_another_direction_of_surface.values(),
                ]
            )
        ]

    def _open_surfaces(self) -> list[HasSupportingSurface]:
        """
        :return: The open surfaces of :attr:`room`, the nearest to the robot first: the
            furniture over its floor that things stand on openly, such as tables, not
            closed containers.
        """
        furniture = variable(Furniture, self.world.semantic_annotations)
        in_room = (
            entity(furniture)
            .where(
                OverFloorPlan(
                    pose=furniture.root.global_pose, floor=self.room.floor.root
                )
            )
            .ordered_by(
                variable=compute_euclidean_planar_distance(
                    body1=furniture.root,
                    body2=self.robot.root,
                    ignore_dimension=Vector3.Z(),
                )
            )
        )
        return [
            candidate
            for candidate in in_room.evaluate()
            if isinstance(candidate, HasSupportingSurface)
            and not isinstance(candidate, HasCaseAsRootBody)
        ]


# %% finding a person


@dataclass(eq=False, repr=False, kw_only=True)
class FindPersonAction(SequentialAction):
    """
    Drives around the furniture and walls to the nearest free place in front of a person
    between :attr:`minimum_viewing_distance` and :attr:`maximum_viewing_distance`, faces
    them and, if a detection is given, asks the perception pipeline to detect them.
    """

    person: Human
    """
    The person to find.
    """

    minimum_viewing_distance: float = 1.5
    """
    The distance in front of the person the robot stands at if that place is free, in
    meters.
    """

    maximum_viewing_distance: float = 2.0
    """
    The farthest distance in front of the person the robot stands at when nearer places
    are occupied, in meters.
    """

    viewing_distance_step: float = 0.1
    """
    How much farther from the person each next place the robot tries lies, in meters.
    """

    detection: RoboKudoQuery | None = None
    """
    What the perception pipeline is asked once the robot faces the person; ``None`` to
    only drive in front of them.
    """

    obstacle_clearance: float
    """
    How much further than its radius the base keeps away from the furniture on the way
    to the person, in meters.
    """

    def create_steps(self) -> list[StatechartNode | Match]:
        free_viewing_poses = self.free_viewing_poses()
        if not free_viewing_poses:
            raise NoFreeSpotInFrontOfPerson(finding=self)
        steps: list[StatechartNode | Match] = [
            a(PathPlanningNavigateAction)(
                planar_goal_pose=variable(Pose2D, domain=free_viewing_poses),
                obstacle_clearance=self.obstacle_clearance,
            ),
            FaceAtAction(look_target=Pose(reference_frame=self.person.root)),
        ]
        if self.detection is not None:
            steps.append(RoboKudoQueryTask(query=self.detection))
        return steps

    def viewing_poses(self) -> list[Pose2D]:
        """
        :return: The poses in front of the person, facing them, from
            :attr:`minimum_viewing_distance` to :attr:`maximum_viewing_distance` in steps
            of :attr:`viewing_distance_step`, nearest first.
        """
        number_of_distances = (
            round(
                (self.maximum_viewing_distance - self.minimum_viewing_distance)
                / self.viewing_distance_step
            )
            + 1
        )
        return [
            Pose2D.from_pose(
                self.world.transform(
                    Pose.from_xyz_rpy(
                        x=distance, yaw=np.pi, reference_frame=self.person.root
                    ),
                    self.world.root,
                )
            )
            for distance in np.linspace(
                self.minimum_viewing_distance,
                self.maximum_viewing_distance,
                number_of_distances,
            )
        ]

    def free_viewing_poses(self) -> list[Pose2D]:
        """
        :return: The :meth:`viewing_poses` at which the robot's base, kept
            :attr:`obstacle_clearance` from obstacles, fits on a floor, nearest first.
        """
        navigable_spaces = [
            floor.navigable_space(robot=self.robot, margin=self.obstacle_clearance)
            for floor in self.world.get_semantic_annotations_by_type(Floor)
        ]
        return [
            viewing_pose
            for viewing_pose in self.viewing_poses()
            if any(
                navigable_space.is_free(
                    point=self.world.transform(
                        viewing_pose.position,
                        navigable_space.search_space.reference_frame,
                    )
                )
                for navigable_space in navigable_spaces
            )
        ]
