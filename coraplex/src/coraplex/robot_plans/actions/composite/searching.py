"""
Actions that look around for an object until they detect it.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from typing_extensions import Iterator, Self

from coraplex.datastructures.enums import DetectionTechnique
from coraplex.locations.base import Location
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
    The poses of another location from which a target is seen from a direction at least
    :attr:`minimum_angle` away from where the base last drove to in an earlier action;
    all of them while it drove nowhere in it.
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

    def candidates(self) -> Iterator[Pose2D]:
        earlier_position = self._earlier_standing_position()
        if earlier_position is None:
            yield from self.location
            return
        target = self.target.to_np()[:2]
        earlier_direction = earlier_position - target
        for candidate in self.location:
            direction = candidate.position.to_np()[:2] - target
            cosine = np.dot(direction, earlier_direction) / (
                np.linalg.norm(direction) * np.linalg.norm(earlier_direction)
            )
            if np.arccos(np.clip(cosine, -1.0, 1.0)) >= self.minimum_angle:
                yield candidate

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
    Drives with the torso down to where the camera sees the top of a surface unhidden,
    raises the torso just far enough for the camera to be as high as it looks, and looks
    along the top until it detects the object, moving it to where it is seen without
    turning it; it fails if no look detects it.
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

    def create_steps(self) -> list[StatechartNode]:
        world = self.world
        surface_box = self.surface.root.collision.as_bounding_box_collection_in_frame(
            world.root
        ).bounding_box()
        above_the_middle = Pose.from_xyz_rpy(
            float(surface_box.center.x),
            float(surface_box.center.y),
            surface_box.max_z + self.look_height,
            reference_frame=world.root,
        )
        detection_box = VolumetricBoundingBox(
            origin=HomogeneousTransformationMatrix(reference_frame=world.root),
            min_x=surface_box.min_x - self.detection_margin,
            min_y=surface_box.min_y - self.detection_margin,
            min_z=surface_box.min_z - self.detection_margin,
            max_x=surface_box.max_x + self.detection_margin,
            max_y=surface_box.max_y + self.detection_margin,
            max_z=surface_box.max_z + self.detection_height,
        )
        camera = self.pointed_camera(robot=self.robot)
        look_targets = self._look_targets(surface_box=surface_box, camera=camera)
        self.looks = [
            LookAtAndDetectAction(
                look_at=LookAtAction(look_target=look_target, camera=camera),
                detect=DetectAction(
                    technique=DetectionTechnique.TYPES,
                    object_sem_annotation=self.object_type,
                    detection_box=detection_box,
                    accept_first_if_multiple=True,
                    trust_detected_orientation=False,
                ),
            )
            for look_target in look_targets
        ]
        torso = self.robot.get_torso_if_specified()
        torso_moves = (
            []
            if torso is None
            else [
                MoveTorsoAction.lifting(
                    robot=self.robot, body=camera.root, height=float(above_the_middle.z)
                )
            ]
        )
        navigate = a(PathPlanningNavigateAction)(
            planar_goal_pose=variable(
                Pose2D,
                domain=ClearViewLocation(
                    location=self._standing_poses(target=above_the_middle),
                    context=self.context,
                    camera=camera,
                    joint_state=(
                        None
                        if torso is None
                        else torso.get_joint_state_by_type(torso_moves[0].torso_state)
                    ),
                    targets=[look_target.position for look_target in look_targets],
                    viewed_region=detection_box,
                ),
            ),
            obstacle_clearance=self.obstacle_clearance,
        )
        return [
            GetReadyToDriveAction(camera=camera),
            navigate,
            *torso_moves,
            TryInOrder(nodes=list(self.looks)),
        ]

    def _standing_poses(self, *, target: Pose) -> Location:
        """
        :param target: The place the robot looks at.
        :return: The poses on :attr:`floors` from which `target` is seen: from another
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

    def _look_targets(
        self, *, surface_box: VolumetricBoundingBox, camera: Camera
    ) -> list[Pose]:
        """
        :param surface_box: The box around :attr:`surface`.
        :param camera: The camera the robot looks with.
        :return: The places above the middle line along the longer side of `surface_box`
            the robot looks at, as many as `camera` needs to take in each of its corners
            from as close as the base gets in front of the middle of that side.
        """
        camera_angle = camera.field_of_view.horizontal_angle
        stand_off = float(self.robot.mobile_base.base_radius) + self.obstacle_clearance
        lower = np.array([surface_box.min_x, surface_box.min_y])
        upper = np.array([surface_box.max_x, surface_box.max_y])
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
                    surface_box.max_z + self.look_height,
                    reference_frame=self.world.root,
                )
            )
        return look_targets


# %% searching a room


@dataclass(eq=False, repr=False, kw_only=True)
class SearchRoomAction(SequentialAction, HasCameraParameter):
    """
    Searches the open surfaces of a room, the nearest first, then each again from
    another direction, until it detects the object on one; it fails if it detects it on
    none.
    """

    object_type: type[SemanticAnnotation]
    """
    The type of the object searched for.
    """

    room: Room
    """
    The room searched.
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
            )
            for surface in surfaces
        }
        self.search_from_another_direction_of_surface = {
            surface: SearchSurfaceAction(
                object_type=self.object_type,
                surface=surface,
                floors=[self.room.floor],
                camera=self.camera,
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
