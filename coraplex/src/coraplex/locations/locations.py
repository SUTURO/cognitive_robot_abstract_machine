"""
Where the robot can stand to reach or to see a target, sampled from costmaps of the
world as it is when they are sampled.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field

import numpy as np
from typing_extensions import Callable, Iterator

from coraplex.datastructures.enums import ReachFraction
from coraplex.locations.base import Location
from coraplex.locations.costmaps import (
    Costmap,
    OccupancyCostmap,
    RingCostmap,
    VisibilityCostmap,
)
from coraplex.plans.context_extensions import RobotAccess, StatementGrounding
from semantic_digital_twin.datastructures.joint_state import JointState
from cramph.context import StatechartContext
from semantic_digital_twin.robots.robot_parts import AbstractRobot, Arm, Camera
from semantic_digital_twin.semantic_annotations.semantic_annotations import Floor
from semantic_digital_twin.spatial_computations.raytracer import RayTracer
from semantic_digital_twin.world_description.geometry import VolumetricBoundingBox
from semantic_digital_twin.world_description.world_entity import Body
from krrood_spatial_math.spatial_types import Point3Dimensional, Pose3Dimensional
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional


@dataclass(kw_only=True)
class CostmapLocation(Location, ABC):
    """
    A location whose candidates are sampled from a costmap of the world as it is when
    they are sampled.
    """

    context: StatechartContext = field(kw_only=True)
    """
    The context of the plan the location is sampled for, whose robot is the one to stand
    and whose world the costmap is built from.
    """

    map_resolution: float = field(default=0.02, kw_only=True)
    """
    Edge length, in meters, of a cell of the costmap the candidates are sampled from.
    """

    map_cells: int = field(default=200, kw_only=True)
    """
    Number of cells along each side of that costmap.
    """

    @property
    def robot(self) -> AbstractRobot:
        """
        :return: The robot to stand.
        """
        return self.context.require_extension(extension_type=RobotAccess).robot

    @property
    def sampling_seed(self) -> int | None:
        """
        :return: The seed of the plan the location is sampled for, so a run can be
            repeated; ``None`` samples afresh each time.
        """
        return self.context.require_extension(
            extension_type=StatementGrounding
        ).sampling_seed

    @abstractmethod
    def costmap(self) -> Costmap:
        """
        :return: The costmap the candidates are sampled from, built from the world as it
            is now.
        """

    def candidates(self) -> Iterator[Pose2Dimensional]:
        return self.costmap().sample(
            number_of_samples=self.number_of_samples, seed=self.sampling_seed
        )

    def _in_world(self, *, pose: Pose3Dimensional) -> Pose3Dimensional:
        """
        :param pose: A pose in any frame of the world.
        :return: Where `pose` is in the world frame now, so a pose given relative to a
            body follows that body.
        """
        world = self.context.world
        return world.transform(spatial_object=pose, target_frame=world.root)


@dataclass(kw_only=True)
class ReachabilityLocation(CostmapLocation):
    """
    Where the robot can stand to reach a target with one arm.
    """

    target_pose: Pose3Dimensional
    """
    The pose the arm is to reach.

    Given relative to a body, it is where that body is when the candidates are sampled.
    """

    arm: Arm
    """
    The arm with which to reach the target.
    """

    reach_fraction: float = ReachFraction.GRASPING
    """
    The fraction of the arm's length the robot stands off the target by.
    """

    ring_standard_deviation: int = field(default=15, kw_only=True)
    """
    How far, in cells, the standing poses spread around the stand-off distance.
    """

    def costmap(self) -> Costmap:
        """
        :return: Standing poses clear of the surroundings, at the arm's reach distance
            around the target.
        """
        target_pose = self._in_world(pose=self.target_pose)
        occupancy = OccupancyCostmap.default_map(
            robot=self.robot,
            target=target_pose,
            resolution=self.map_resolution,
            cells=self.map_cells,
        )
        ring = RingCostmap.from_arm_reach_distance(
            arm=self.arm,
            origin=target_pose,
            reach_fraction=self.reach_fraction,
            resolution=self.map_resolution,
            cells=self.map_cells,
            standard_deviation=self.ring_standard_deviation,
        )
        return occupancy & ring

    def candidates(self) -> Iterator[Pose2Dimensional]:
        """
        :return: The poses sampled from the costmap, in the order they were sampled,
            leaving out those farther from the target along the floor than the arm is
            long, since the target cannot be reached from there.
        """
        target = self._in_world(pose=self.target_pose).position
        arm_length = float(self.arm.approximate_length())
        for candidate in super().candidates():
            offset = candidate.position.to_np()[:2] - target.to_np()[:2]
            if np.linalg.norm(offset) <= arm_length:
                yield candidate


@dataclass(kw_only=True)
class VisibilityLocation(CostmapLocation):
    """
    Where the robot can stand to see a target with its camera.
    """

    target_pose: Pose3Dimensional
    """
    The pose that should be visible.

    Given relative to a body, it is where that body is when the candidates are sampled.
    """

    def costmap(self) -> Costmap:
        """
        :return: Standing poses clear of the surroundings from which the target is in
            view.
        """
        target_pose = self._in_world(pose=self.target_pose)
        camera = self.robot.get_default_camera()
        occupancy = OccupancyCostmap.default_map(
            robot=self.robot,
            target=target_pose,
            resolution=self.map_resolution,
            cells=self.map_cells,
        )
        visibility = VisibilityCostmap(
            minimum_height=camera.minimal_height,
            maximum_height=camera.maximal_height,
            world=self.context.world,
            width=self.map_cells,
            height=self.map_cells,
            resolution=self.map_resolution,
            origin=target_pose,
        )
        return occupancy & visibility


# %% keeping some of the poses of another location


@dataclass(kw_only=True)
class LocationFilter(Location, ABC):
    """
    The poses of another location that pass a test, in the order that location offers
    them.
    """

    location: Location
    """
    The location whose poses are tested.
    """

    @abstractmethod
    def build_candidate_test(self) -> Callable[[Pose2Dimensional], bool]:
        """
        :return: The test a pose of :attr:`location` passes to be offered, built from
            the world as it is now.
        """

    def candidates(self) -> Iterator[Pose2Dimensional]:
        return filter(self.build_candidate_test(), self.location)


@dataclass(kw_only=True)
class RobotLocationFilter(LocationFilter, ABC):
    """
    A filter whose test depends on the robot of the plan the location is sampled for.
    """

    context: StatechartContext
    """
    The context of the plan the location is sampled for, whose robot is the one to
    stand.
    """

    @property
    def robot(self) -> AbstractRobot:
        """
        :return: The robot to stand.
        """
        return self.context.require_extension(extension_type=RobotAccess).robot


# %% seeing a target from close by


@dataclass(kw_only=True)
class CloseVisibilityLocation(VisibilityLocation):
    """
    Where the robot can stand to see a target with its camera, the likelier the closer
    it stands to the distance one of its arms grasps from.
    """

    arm: Arm
    """
    The arm whose grasping distance the robot prefers to stand off the target by.
    """

    reach_fraction: float = ReachFraction.GRASPING
    """
    The fraction of :attr:`arm`'s length the preferred distance is.
    """

    ring_standard_deviation: int = 5
    """
    How far, in cells, the standing poses spread around the preferred distance.
    """

    def costmap(self) -> Costmap:
        """
        :return: The costmap of :meth:`VisibilityLocation.costmap`, rated by how close a
            pose stands to the preferred distance.
        """
        return super().costmap() & RingCostmap.from_arm_reach_distance(
            arm=self.arm,
            origin=self._in_world(pose=self.target_pose),
            reach_fraction=self.reach_fraction,
            resolution=self.map_resolution,
            cells=self.map_cells,
            standard_deviation=self.ring_standard_deviation,
        )


@dataclass(kw_only=True)
class ClearViewLocation(RobotLocationFilter):
    """
    Poses from which :attr:`camera` has a clear view of every one of :attr:`targets`
    after the robot takes :attr:`joint_state`.

    The robot and objects in :attr:`viewed_region` do not block it.
    """

    camera: Camera
    """
    The camera that is to see the targets.
    """

    joint_state: JointState | None = None
    """
    The joint state the robot takes before looking.

    None keeps its current state.
    """

    targets: list[Point3Dimensional]
    """
    The points the camera is to see.
    """

    viewed_region: VolumetricBoundingBox
    """
    The region the targets lie in, whose contents may be what the robot looks for.
    """

    def build_candidate_test(self) -> Callable[[Pose2Dimensional], bool]:
        world = self.context.world
        with world.reset_state_context():
            if self.joint_state is not None:
                self.joint_state.apply_to(world=world)
            base_T_camera = world.compute_forward_kinematics_np(
                root=self.robot.root, tip=self.camera.root
            )
        robot_bodies = set(
            world.get_kinematic_structure_entities_of_branch(root=self.robot.root)
        )
        targets = np.array(
            [
                world.transform(spatial_object=target, target_frame=world.root).to_np()[
                    :3
                ]
                for target in self.targets
            ]
        )
        ray_tracer = RayTracer(world=world)

        def has_a_clear_view(candidate: Pose2Dimensional) -> bool:
            """
            :param candidate: A pose of :attr:`location`.
            :return: Whether nothing hides a target from the camera at that pose.
            """
            camera_position = (
                world.transform(
                    spatial_object=candidate.pose, target_frame=world.root
                ).to_np()
                @ base_T_camera
            )[:3, 3]
            hits = ray_tracer.ray_test(
                origin_points=np.tile(camera_position, (len(targets), 1)),
                target_points=targets,
                multiple_hits=True,
            )
            hit_distances = np.linalg.norm(hits.hit_points - camera_position, axis=1)
            target_distances = np.linalg.norm(targets - camera_position, axis=1)
            return not any(
                body not in robot_bodies
                and distance < target_distances[ray_index]
                and not self.viewed_region.contains(
                    point=Point3Dimensional(*point, reference_frame=world.root)
                )
                for point, distance, ray_index, body in zip(
                    hits.hit_points, hit_distances, hits.ray_indices, hits.bodies
                )
            )

        return has_a_clear_view


# %% where the base can stand


@dataclass(kw_only=True)
class NavigableLocation(RobotLocationFilter):
    """
    The poses of another location at which the robot's base stands in the free space of
    one of the floors.
    """

    floors: list[Floor]
    """
    The floors the base may stand on.
    """

    obstacle_clearance: float = 0.0
    """
    How much further than its radius the base keeps away from obstacles, in meters.
    """

    def build_candidate_test(self) -> Callable[[Pose2Dimensional], bool]:
        free_spaces = [
            floor.navigable_space(robot=self.robot, margin=self.obstacle_clearance)
            for floor in self.floors
        ]
        return lambda candidate: any(
            free_space.is_free(point=candidate.position) for free_space in free_spaces
        )


# %% standing in front of a target


@dataclass(kw_only=True)
class FrontLocation(Location):
    """
    The poses straight in front of a target, facing it.
    """

    target: Body
    """
    The body to stand in front of, whose x-axis points to its front.
    """

    distances: list[float]
    """
    How far from the target the poses are, in meters, in the order to try them.
    """

    def candidates(self) -> Iterator[Pose2Dimensional]:
        world = self.target._world
        for distance in self.distances[: self.number_of_samples]:
            target_P_standing = Pose3Dimensional.from_xyz_rpy(
                x=distance, yaw=np.pi, reference_frame=self.target
            )
            yield Pose2Dimensional.from_pose(
                pose=world.transform(
                    spatial_object=target_P_standing, target_frame=world.root
                )
            )
