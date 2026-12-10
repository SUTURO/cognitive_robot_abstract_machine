"""
The HSR searches the floor in front of the washing machine for the laundry basket, lifts
a T-shirt out of it and drops it on the desk beside the washing machine. Simulate it with
``python demo.py``; on the real HSR, with its Giskard and the engine running, start the
wrist's wrench compensation from the repository and the demonstration from here::

    python3 giskardpy/scripts/ros2-tools/hsrb_wrench_compensation.py
    python real_hsr.py
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import StrEnum
from random import Random

import mujoco
import numpy as np
import trimesh
from exceptions import LaundryBasketNotFound

from krrood.patterns.called_positionally import called_positionally
from coraplex.demonstrations import RobotDemonstration
from coraplex.plans.context_extensions import RobotAccess
from coraplex.perception import LaundryBasketPerception, LaundryGraspPerception
from coraplex.plans.received_world_updates import ReceivedWorldUpdates
from coraplex.robot_plans.plan_transformations import (
    ReleaseWhatTheGripperLetsGo,
    WeldWhatTheGripperTakes,
)
from coraplex.plans.executors import (
    PhysicallySimulatedPlanExecutor,
    PlanExecutor,
    SimulatedPlanExecutor,
)
from coraplex.robot_plans.actions.core.navigation import LookAtAction, NavigateAction
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from coraplex.robot_plans.actions.core.robot_body import (
    MoveManipulatorAction,
    MoveTorsoAction,
    ParkArmsAction,
    SetGripperAction,
)
from cramph.composites import RepeatUntil, Sequence, StatementNode, TryInOrder
from cramph.context import ContextExtension, StatechartContext
from cramph.data_types import ObservationStateValue
from cramph.monitors import CountNodeResets
from cramph.node import StatechartNode, SucceedsOnObservingTrue
from cramph.statechart import Statechart
from cramph.world_modification_nodes import MoveBranch
from giskardpy.motion_statechart.ros2_nodes.force_torque_monitor import (
    AverageForceLimit,
)
from giskardpy.motion_statechart.ros2_nodes.force_torque_tare import (
    RetareForceTorqueSensor,
)
from krrood.entity_query_language.factories import a, variable_from
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Point3,
    Pose,
    Pose2D,
)
from robokudo.analysis_engine_process import (
    AnalysisEngineModule,
    AnalysisEngineProcess,
)
from robokudo.io.simulated_camera import RoboKudoSimulatedPerception
from semantic_digital_twin.adapters.multi_sim import MujocoSim
from semantic_digital_twin.adapters.ros.world_fetcher import FetchWorldServer
from semantic_digital_twin.adapters.ros.world_synchronizer import WorldSynchronizer
from semantic_digital_twin.datastructures.definitions import GripperState, TorsoState
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.pipeline.mesh_decomposition.vhacd import (
    VHACDMeshDecomposer,
)
from semantic_digital_twin.predefined_maps.kitchen_environment import (
    KitchenEnvironment,
)
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.robots.robot_parts import AbstractRobot, Arm
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Cloth,
    Desk,
    Floor,
    LaundryBasket,
    TShirt,
)
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.cloth import GarmentFile
from semantic_digital_twin.world_description.geometry import Color, Mesh, Scale
from semantic_digital_twin.world_description.inertial_properties import (
    InertiaTensor,
    Inertial,
)
from semantic_digital_twin.world_description.shape_collection import ShapeCollection

# %% crumpling a garment


@dataclass(kw_only=True)
class Fold:
    """
    A fold laying the part of a garment beyond a straight crease over the rest of it.

    Every layer bends around an axis above the crease on a half circle, one axis shared
    by the layers it lies no further above than :attr:`largest_bend_radius`, so those on
    top end up inside the fold and the part laid over lands above them.
    """

    garment_T_crease: HomogeneousTransformationMatrix
    """
    The crease in the frame of the garment, whose z-axis points up: its x-axis runs
    along the crease and its y-axis points into the part that is laid over.
    """

    clearance: float
    """
    How far above the garment's highest point the shared axis lies, in metres.
    """

    largest_bend_radius: float
    """
    The widest a layer bends, in metres, so that a layer lying far below the shared axis
    drapes over instead of standing up in a loop.
    """

    def lay_over(self, *, surface: trimesh.Trimesh) -> None:
        """
        Fold the garment's surface in place.

        :param surface: The garment's surface, in the garment's frame.
        """
        surface.apply_transform(self.garment_T_crease.inverse().to_np())
        shared_axis_height = surface.bounds[1][2] + self.clearance
        folded_vertices = []
        for x, y, z in surface.vertices.tolist():
            if y <= 0.0:
                folded_vertices.append([x, y, z])
                continue
            bend_radius = min(shared_axis_height - z, self.largest_bend_radius)
            axis_height = z + bend_radius
            bend_angle = y / bend_radius
            if bend_angle < math.pi:
                folded_vertices.append(
                    [
                        x,
                        bend_radius * math.sin(bend_angle),
                        axis_height - bend_radius * math.cos(bend_angle),
                    ]
                )
            else:
                folded_vertices.append(
                    [x, math.pi * bend_radius - y, axis_height + bend_radius]
                )
        surface.vertices = folded_vertices
        surface.apply_transform(self.garment_T_crease.to_np())


@dataclass(kw_only=True)
class WrinkleWave:
    """
    Parallel wrinkles running across a garment.
    """

    direction: float
    """
    The direction across the wrinkles, as the angle from the garment's x-axis, in
    radians.
    """

    spacing: float
    """
    The distance between neighbouring wrinkles, in metres.
    """

    phase: float
    """
    Where along :attr:`direction` the wrinkles lie, as the phase of the wave at the
    garment's origin, in radians.
    """

    def elevation(self, *, x: float, y: float) -> float:
        """
        :param x: The x-coordinate of a point of the garment, in its frame.
        :param y: The y-coordinate of the point, in the garment's frame.
        :return: How far the wrinkles raise the garment at the point, relative to their
            depth, from -1 to 1.
        """
        distance = x * math.cos(self.direction) + y * math.sin(self.direction)
        return math.sin(2 * math.pi * distance / self.spacing + self.phase)


@dataclass(kw_only=True)
class Crumpling:
    """
    How a garment lying flat is crumpled up: turned, folded over and over across its
    longer side until it fits a footprint, settling under its own weight after each
    fold, then wrinkled, with a tuft pulled up from the middle of its top.

    Its randomness is fixed by :attr:`seed`, so the garment crumples alike in every run.
    """

    seed: int
    """
    The seed of the garment's random turn, creases and wrinkles.
    """

    largest_extent: float
    """
    The most the crumpled garment may span along the x- and the y-axis of its frame, in
    metres.
    """

    crease_skew: float = 0.25
    """
    The most a crease turns away from running straight across the garment's longer side,
    in radians.
    """

    fold_clearance: float = 0.008
    """
    How far above the garment's highest point a fold's layers bend around, in metres.
    """

    largest_bend_radius: float = 0.03
    """
    The widest a layer bends in a fold, in metres.
    """

    settled_height_ratio: float = 0.7
    """
    How much of its height the garment keeps when a fold settles under its own weight.
    """

    wrinkle_depth: float = 0.006
    """
    How far the wrinkles typically raise and lower the garment, in metres.
    """

    wrinkle_spacing: float = 0.08
    """
    The typical distance between neighbouring wrinkles, in metres.

    Each wave of wrinkles is spaced between half and one and a half times as far.
    """

    wrinkle_wave_count: int = 6
    """
    How many waves of wrinkles, each running in its own direction, overlap.
    """

    tuft_height: float = 0.06
    """
    How high the tuft is pulled up above the garment around it, in metres.
    """

    tuft_width: float = 0.02
    """
    How far from its middle the tuft has sunk to :math:`1/e` of its height, in metres.
    """

    def crumple(self, *, surface: trimesh.Trimesh) -> None:
        """
        Crumple a garment's surface in place.

        :param surface: The garment's surface lying flat, its z-axis pointing up. It is
            left with the middle of its footprint and its underside at the origin.
        """
        random_numbers = Random(self.seed)
        surface.apply_transform(
            HomogeneousTransformationMatrix.from_xyz_rpy(
                yaw=random_numbers.uniform(0.0, 2 * math.pi)
            ).to_np()
        )
        self.fold_until_it_fits(surface=surface, random_numbers=random_numbers)
        (min_x, min_y, _), (max_x, max_y, _) = surface.bounds.tolist()
        surface.apply_translation([-(min_x + max_x) / 2, -(min_y + max_y) / 2, 0.0])
        self.wrinkle(surface=surface, random_numbers=random_numbers)
        surface.apply_translation([0.0, 0.0, -surface.bounds[0][2]])

    def fold_until_it_fits(
        self, *, surface: trimesh.Trimesh, random_numbers: Random
    ) -> None:
        """
        Fold the garment's surface in place across its longer side, through the middle
        of its footprint, until it spans no more than :attr:`largest_extent`.

        :param surface: The garment's surface, its z-axis pointing up.
        :param random_numbers: The source of the creases' skews and of which side of
            them is laid over.
        """
        (min_x, min_y, _), (max_x, max_y, _) = surface.bounds.tolist()
        while max(max_x - min_x, max_y - min_y) > self.largest_extent:
            crease_across_x = max_x - min_x >= max_y - min_y
            Fold(
                garment_T_crease=HomogeneousTransformationMatrix.from_xyz_rpy(
                    x=(min_x + max_x) / 2,
                    y=(min_y + max_y) / 2,
                    yaw=(math.pi / 2 if crease_across_x else 0.0)
                    + random_numbers.uniform(-self.crease_skew, self.crease_skew)
                    + random_numbers.choice([0.0, math.pi]),
                ),
                clearance=self.fold_clearance,
                largest_bend_radius=self.largest_bend_radius,
            ).lay_over(surface=surface)
            surface.apply_scale([1.0, 1.0, self.settled_height_ratio])
            (min_x, min_y, _), (max_x, max_y, _) = surface.bounds.tolist()

    def wrinkle(self, *, surface: trimesh.Trimesh, random_numbers: Random) -> None:
        """
        Raise and lower the garment's surface in place by waves of wrinkles and by the
        tuft over its origin.

        :param surface: The garment's surface, its z-axis pointing up.
        :param random_numbers: The source of the waves of wrinkles.
        """
        waves = [
            WrinkleWave(
                direction=random_numbers.uniform(0.0, 2 * math.pi),
                spacing=random_numbers.uniform(
                    self.wrinkle_spacing / 2, 3 * self.wrinkle_spacing / 2
                ),
                phase=random_numbers.uniform(0.0, 2 * math.pi),
            )
            for _ in range(self.wrinkle_wave_count)
        ]
        wave_depth = self.wrinkle_depth / math.sqrt(len(waves))
        surface.vertices = [
            [
                x,
                y,
                z
                + wave_depth * sum(wave.elevation(x=x, y=y) for wave in waves)
                + self.tuft_height * math.exp(-(x**2 + y**2) / self.tuft_width**2),
            ]
            for x, y, z in surface.vertices.tolist()
        ]


# %% the grasp assumed in place of perception


@dataclass(eq=False, repr=False, kw_only=True)
class AssumedLaundryGrasp(SucceedsOnObservingTrue, StatechartNode):
    """
    Statechart node that records on a T-shirt a pinch from above on its highest point,
    where RoboKudo's doing-laundry engine grasps the laundry, in place of
    :class:`~coraplex.perception.LaundryGraspPerception` while the simulation has no
    perception.
    """

    t_shirt: TShirt
    """
    The T-shirt on top of the laundry in the basket.
    """

    def on_tick(self) -> ObservationStateValue:
        """
        :meth:`StatechartNode.on_tick`, recording the pinch where the T-shirt lies now
        and observing true.
        """
        world = self.context.world
        [surface] = self.t_shirt.root.visual.shapes
        x, y, z = max(
            surface.mesh_in_frame(world.root).vertices.tolist(),
            key=lambda vertex: vertex[2],
        )
        with world.modify_world():
            self.t_shirt.update_pinch_pose(
                pinch_pose=Pose.from_xyz_rpy(
                    x=x,
                    y=y,
                    z=z,
                    pitch=math.pi / 2,
                    reference_frame=world.root,
                )
            )
        return ObservationStateValue.TRUE


# %% holding the T-shirt in a simulated run


@dataclass(kw_only=True)
class GraspWeldingPlanExecutor(PhysicallySimulatedPlanExecutor):
    """
    Performs a plan in MuJoCo like :class:`PhysicallySimulatedPlanExecutor`, holding what
    the hand closes on welded to it until the hand opens again, see
    :class:`WeldWhatTheGripperTakes`, since friction holds the rigid stand-ins of the
    T-shirts only at their narrow peak.
    """

    def __post_init__(self) -> None:
        """
        Add :class:`WeldWhatTheGripperTakes` and :class:`ReleaseWhatTheGripperLetsGo` to
        :attr:`plan_adaptations`.
        """
        self.plan_adaptations = [
            *self.plan_adaptations,
            WeldWhatTheGripperTakes(simulation=self.simulation),
            ReleaseWhatTheGripperLetsGo(simulation=self.simulation),
        ]
        super().__post_init__()


# %% the scene


class SceneBody(StrEnum):
    """
    The names of the bodies the demonstration adds to the kitchen environment.

    .. note:: The world is given the plain names, since a copy of it serialises its
        bodies' names, and this module may not be importable where it is read back.
    """

    LAUNDRY_BASKET = "laundry_basket"
    BOTTOM_LEFT_T_SHIRT = "bottom_left_t_shirt"
    BOTTOM_RIGHT_T_SHIRT = "bottom_right_t_shirt"
    TOP_T_SHIRT = "top_t_shirt"
    LAUNDRY = "laundry"
    """
    A cloth without collision geometry lying on the basket's bottom, standing for the
    laundry whose shape perception does not know, which a real run takes hold of.
    """
    SEEN_LAUNDRY_BASKET = "seen_laundry_basket"
    """
    A basket without collision geometry where RoboKudo's doing-laundry engine answered
    that it saw the basket, which a simulated run with perception acts on.
    """


@dataclass(kw_only=True)
class CrumpledTShirt:
    """
    A rigid stand-in for a T-shirt lying crumpled in the basket, made from
    :attr:`GarmentFile.T_SHIRT`: drawn as its crumpled surface, it collides as the
    convex parts that surface decomposes into.
    """

    name: SceneBody
    """
    The name of the T-shirt's body.
    """

    basket_T_t_shirt: HomogeneousTransformationMatrix
    """
    Where the middle of the T-shirt's underside lies, relative to the middle of the
    basket's underside.
    """

    crumpling: Crumpling
    """
    How the T-shirt is crumpled up.
    """

    garment_scale: float = 0.8
    """
    How large the T-shirt is relative to :attr:`GarmentFile.T_SHIRT`, which is larger
    than most.
    """

    largest_triangle_side: float = 0.02
    """
    The longest side a triangle of the T-shirt's surface has before it is crumpled, in
    metres, short enough for its folds to bend smoothly.
    """

    collision_decomposer: VHACDMeshDecomposer = field(
        default_factory=lambda: VHACDMeshDecomposer(max_convex_hulls=16)
    )
    """
    Decomposes the crumpled T-shirt into the convex parts it collides as.
    """

    mass: float = 0.2
    """
    The mass of the T-shirt, in kilograms.
    """

    color: Color = field(default_factory=Color.BLUE)
    """
    The color the T-shirt is drawn in.
    """

    def body_specification(self) -> BodySpecification:
        """
        :return: The T-shirt as a free body whose frame lies in the middle of its
            underside.
        """
        surface = Mesh(
            filename=str(GarmentFile.T_SHIRT),
            scale=Scale(self.garment_scale, self.garment_scale, self.garment_scale),
        ).mesh
        surface.merge_vertices(merge_tex=True, merge_norm=True)
        surface = surface.subdivide_to_size(max_edge=self.largest_triangle_side)
        self.crumpling.crumple(surface=surface)
        visual = Mesh.from_trimesh(mesh=surface)
        visual.color = self.color
        length, width, height = surface.extents.tolist()
        return BodySpecification(
            name=self.name.value,
            shapes=ShapeCollection(self.collision_decomposer.apply_to_mesh(visual)),
            visual_shapes=ShapeCollection([visual]),
            inertial=Inertial(
                mass=self.mass,
                center_of_mass=Point3(z=height / 2),
                inertia=InertiaTensor.from_values(
                    ixx=self.mass * (width**2 + height**2) / 12,
                    iyy=self.mass * (length**2 + height**2) / 12,
                    izz=self.mass * (length**2 + width**2) / 12,
                    ixy=0.0,
                    ixz=0.0,
                    iyz=0.0,
                ),
            ),
            connection_specification=Connection6DoFSpecification(),
        )


# %% the demonstration


@dataclass(kw_only=True)
class LaundryBasketDemonstration(RobotDemonstration):
    """
    The robot finds the laundry basket in front of the washing machine, drives to it,
    looks into it, lifts the top T-shirt out of the basket by a grasp on the highest
    point of the laundry and drops it on the desk next to the washing machine.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The HSR, the robot of the doing-laundry challenge.
    """

    ros_node_name: str = "hsr_laundry_basket_demo"
    """
    The name of the demonstration's ROS node.
    """

    executor_type: type[PlanExecutor] = PhysicallySimulatedPlanExecutor
    """
    Performs the plan in MuJoCo by default, where friction alone holds the lifted
    T-shirt, or welded to the hand by a :class:`GraspWeldingPlanExecutor`. A
    :class:`~coraplex.plans.executors.RealRobotPlanExecutor` performs it on the real
    HSR, whose hand moves through the trajectory server of its gripper controller.
    """

    collision_avoidance: bool = True
    """
    On, since the HSR moves its whole body with its arm and has to keep it clear of the
    basket.
    """

    washing_machine_pose: HomogeneousTransformationMatrix = field(
        default_factory=lambda: HomogeneousTransformationMatrix.from_xyz_rpy(
            x=0.09175, y=2.073, yaw=math.pi
        )
    )
    """
    Where the washing machine stands in the lab, against the living room's wall beside
    the desk, as the kitchen environment of ``suturo_dev`` places it. The room lies
    along the negative x-axis of this frame.
    """

    basket_distance_from_washing_machine: float = 0.8
    """
    How far in front of the washing machine the middle of the basket stands in a
    simulated run, in metres.
    """

    basket_search_standing_distance: float = 2.0
    """
    How far in front of the washing machine the robot's base stands to search the floor
    for the basket, in metres, far enough for the head camera to look down on all of it.
    """

    basket_search_spots: list[Point3] = field(
        default_factory=lambda: [Point3(x=-0.8, y=y) for y in (0.0, 0.35, -0.35)]
    )
    """
    The spots on the floor in front of the washing machine a run with perception looks
    at for the basket, one after another, in the frame of :attr:`washing_machine_pose`.
    """

    basket_scale: Scale = field(default_factory=lambda: Scale(0.35, 0.5, 0.25))
    """
    The outer size of the basket.
    """

    robot_start_pose: HomogeneousTransformationMatrix = field(
        default_factory=lambda: HomogeneousTransformationMatrix.from_xyz_rpy(
            x=3.5, y=2.4, yaw=math.pi
        )
    )
    """
    Where the robot starts in a simulated run, facing the washing machine across the
    living room.
    """

    basket_search_attempts: int = 3
    """
    How often a run with perception looks at every one of :attr:`basket_search_spots`
    before it gives up, since each answer comes from a single camera frame, which can miss the
    basket.
    """

    simulated_perception: RoboKudoSimulatedPerception | None = None
    """
    :attr:`RobotDemonstration.simulated_perception`: RoboKudo's doing-laundry engine
    seeing through the HSR's simulated head camera, or None for a simulated run that
    assumes where to take hold of the laundry, see :class:`AssumedLaundryGrasp`.
    """

    world_server: FetchWorldServer | None = field(init=False, default=None)
    """
    Serves the world of a simulated run to RoboKudo, as the HSR's Giskard serves it on
    the real HSR, None while it is not served.
    """

    world_synchronizer: WorldSynchronizer | None = field(init=False, default=None)
    """
    Keeps the served world in step with RoboKudo's copy of it, None while it is not
    served. What RoboKudo sends waits for the plan's executor to take it in, see
    :class:`~coraplex.plans.received_world_updates.ReceivedWorldUpdates`.
    """

    basket_searches: list[LaundryBasketPerception] = field(
        init=False, default_factory=list
    )
    """
    The nodes of a run with perception that ask RoboKudo's doing-laundry engine for the
    basket, one for each of :attr:`basket_search_spots`, holding the engine's answers.
    """

    perceived_basket: LaundryBasket | None = field(init=False, default=None)
    """
    The basket a run with perception acts on, see :meth:`perform_plan`, None before the
    run searched for it.
    """

    lifted_weight_limit: float = 2.5
    """
    The most the laundry a real run lifted may weigh on the wrist's force/torque sensor
    to count as a single T-shirt, in newtons.

    .. note:: A placeholder until it is measured with T-shirts on the real HSR.
    """

    pick_up_attempts: int = 3
    """
    How often a real run lifts laundry out of the basket before it gives up on lifting a
    single T-shirt.
    """

    standing_distance: float = 0.65
    """
    How far in front of the middle of the basket the robot's base stands to take the
    laundry out, in metres, leaving room for a real basket the found one is off from.
    """

    pinch_depth: float = 0.02
    """
    How far past the top of the laundry, along the grasp's approach, the fingers close,
    in metres.
    """

    approach_clearance: float = 0.2
    """
    How far above the T-shirt the gripper opens before it comes down, in metres, enough
    to clear the basket's rim.
    """

    lift_height: float = 0.3
    """
    How far the gripper lifts the T-shirt above where it took hold of it, in metres.
    """

    desk_standing_distance: float = 0.75
    """
    How far in front of the middle of the desk the robot's base stands to drop the
    T-shirt on it, in metres.
    """

    drop_distance_into_desk: float = 0.1
    """
    How far from the middle of the desk towards the robot the hand lets go of the
    T-shirt, in metres.
    """

    drop_height: float = 0.25
    """
    How far above the desk's top the hand lets go of the T-shirt, in metres, enough for
    the T-shirt hanging from it to clear the desk.
    """

    friction_cone: mujoco.mjtCone = mujoco.mjtCone.mjCONE_ELLIPTIC
    """
    The friction cone the contacts use: the elliptic cone is the exact one, where the
    default pyramid only approximates it and lets a held T-shirt creep between the
    fingers.
    """

    impedance_ratio: float = 10.0
    """
    How much harder sliding is than pressing in: MuJoCo's own guidance for grasping with
    an elliptic cone.
    """

    no_slip_iterations: int = 10
    """
    Passes spent removing the slip soft contacts leave, so a held T-shirt stays where
    the fingers hold it.
    """

    t_shirts: list[CrumpledTShirt] = field(
        default_factory=lambda: [
            CrumpledTShirt(
                name=SceneBody.BOTTOM_LEFT_T_SHIRT,
                basket_T_t_shirt=HomogeneousTransformationMatrix.from_xyz_rpy(y=0.115),
                crumpling=Crumpling(seed=7, largest_extent=0.21, tuft_height=0.0),
            ),
            CrumpledTShirt(
                name=SceneBody.BOTTOM_RIGHT_T_SHIRT,
                basket_T_t_shirt=HomogeneousTransformationMatrix.from_xyz_rpy(y=-0.115),
                crumpling=Crumpling(seed=8, largest_extent=0.21, tuft_height=0.0),
                color=Color.GREEN(),
            ),
            CrumpledTShirt(
                name=SceneBody.TOP_T_SHIRT,
                basket_T_t_shirt=HomogeneousTransformationMatrix.from_xyz_rpy(z=0.065),
                crumpling=Crumpling(seed=9, largest_extent=0.3),
                color=Color.RED(),
            ),
        ]
    )
    """
    The T-shirts a simulated run puts into the basket: two side by side on its bottom
    and one lying across both, whose tuft is the highest point of the laundry.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(
            self.used_robot, localization_pose=self.robot_start_pose
        )

    @called_positionally
    def is_scene_populated(self, world: World) -> bool:
        return len(world.get_semantic_annotations_by_type(Floor)) > 0

    @property
    def is_simulated(self) -> bool:
        """
        Whether the plan is performed in a simulation.
        """
        return issubclass(self.executor_type, SimulatedPlanExecutor)

    @property
    def perceives_with_robokudo(self) -> bool:
        """
        Whether RoboKudo's doing-laundry engine finds the basket and the grasp: in every
        real run, and in a simulated run given :attr:`simulated_perception`.
        """
        return not self.is_simulated or self.simulated_perception is not None

    @property
    def basket_pose(self) -> HomogeneousTransformationMatrix:
        """
        :return: Where the middle of the basket's underside stands,
            :attr:`basket_distance_from_washing_machine` in front of the washing
            machine, its open side up and the side the robot takes the laundry out from
            facing the room.
        """
        return self.washing_machine_pose @ HomogeneousTransformationMatrix.from_xyz_rpy(
            x=-self.basket_distance_from_washing_machine, yaw=math.pi
        )

    @property
    def basket_root_pose(self) -> HomogeneousTransformationMatrix:
        """
        :return: Where the basket's body frame, in the middle of the basket, lies when
            the middle of its underside stands at :attr:`basket_pose`.
        """
        return self.basket_pose @ HomogeneousTransformationMatrix.from_xyz_rpy(
            z=self.basket_scale.z / 2
        )

    @called_positionally
    def populate_scene(self, world: World) -> None:
        """
        Stand the laundry basket in front of the washing machine in a simulated run, see
        :attr:`basket_pose`. Without perception it is annotated as a basket and holds the
        laundry of unknown shape, see :attr:`SceneBody.LAUNDRY`; with perception the
        basket in the world is the one RoboKudo's doing-laundry engine records.
        """
        if not self.is_simulated:
            return
        if self.perceives_with_robokudo:
            LaundryBasket.get_default_root_kinematic_structure_entity_specification(
                name=SceneBody.LAUNDRY_BASKET.value,
                scale=self.basket_scale,
                connection_specification=Connection6DoFSpecification(),
            ).spawn(world, parent_T_self=self.basket_root_pose)
            return
        with world.modify_world():
            basket = LaundryBasket.create_with_new_body_in_world(
                name=SceneBody.LAUNDRY_BASKET.value,
                world=world,
                world_root_T_self=self.basket_root_pose,
                parent_connection_specification=Connection6DoFSpecification(),
                scale=self.basket_scale,
            )
        laundry = BodySpecification(name=SceneBody.LAUNDRY.value).spawn(
            world,
            parent=basket.root,
            parent_T_self=HomogeneousTransformationMatrix.from_xyz_rpy(
                z=-self.basket_scale.z / 2
            ),
        )
        with world.modify_world():
            world.add_semantic_annotation(
                Cloth(root=laundry, pinch_depth=self.pinch_depth)
            )

    def build_simulated_world(self) -> World:
        """
        :meth:`RobotDemonstration.build_simulated_world`, with :attr:`t_shirts` lying in
        the basket, annotated as T-shirts only for a run without perception. A run with
        perception gains the frame RoboKudo's camera is localized in, at the world's root.
        """
        world = super().build_simulated_world()
        for t_shirt in self.t_shirts:
            body = t_shirt.body_specification().spawn(world)
            world_T_t_shirt = self.basket_pose @ t_shirt.basket_T_t_shirt
            world_T_t_shirt.reference_frame = world.root
            body.parent_connection.origin = world_T_t_shirt
            if self.perceives_with_robokudo:
                continue
            with world.modify_world():
                world.add_semantic_annotation(
                    TShirt(root=body, pinch_depth=self.pinch_depth)
                )
        if self.perceives_with_robokudo:
            BodySpecification(name=self.simulated_perception.camera_frames.tf_to).spawn(
                world
            )
        return world

    def acquire_world(self) -> World:
        """
        :meth:`RobotDemonstration.acquire_world`, with the robot's base allowed to touch
        the floors it rolls on, which its collision avoidance would keep it away from. A
        simulated run with perception serves the world to RoboKudo.
        """
        world = super().acquire_world()
        if self.is_simulated and self.perceives_with_robokudo:
            self.world_synchronizer = WorldSynchronizer(
                node=self.ros_node, _world=world, defer_incoming_updates=True
            )
            self.world_server = FetchWorldServer(node=self.ros_node, world=world)
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        with world.modify_world():
            world.collision_manager.add_ignore_collision_rule(
                AllowCollisionBetweenGroups(
                    body_group_a=[robot.mobile_base.root],
                    body_group_b=[
                        floor.root
                        for floor in world.get_semantic_annotations_by_type(Floor)
                    ],
                )
            )
        return world

    @called_positionally
    def create_executor(self, world: World) -> PlanExecutor:
        """
        :meth:`RobotDemonstration.create_executor`, taking in what RoboKudo records in
        the served world before every tick.
        """
        executor = super().create_executor(world)
        if self.world_synchronizer is not None:
            executor.extensions.append(
                ReceivedWorldUpdates(world_synchronizer=self.world_synchronizer)
            )
        return executor

    @called_positionally
    def build_context_extensions(self, world: World) -> list[ContextExtension]:
        return [
            RobotAccess(
                robot=world.get_semantic_annotations_by_type(self.used_robot)[0]
            )
        ]

    @called_positionally
    def perform_plan(self, world: World) -> None:
        """
        :meth:`RobotDemonstration.perform_plan`, after a run with perception found the
        basket with RoboKudo's doing-laundry engine, see
        :meth:`build_basket_search_statechart`, and made sure it holds laundry to pinch.
        A simulated run acts on a basket placed where the engine answered it saw one,
        see :meth:`add_seen_basket`, ignoring the baskets the engine records; a real run
        acts on the basket the engine recorded there.

        :raises LaundryBasketNotFound: If the engine found no basket in any attempt.
        """
        if self.perceives_with_robokudo:
            self.execute_statechart(world, self.build_basket_search_statechart)
            successful_search = next(
                (
                    search
                    for search in self.basket_searches
                    if search.seen_basket_pose is not None
                ),
                None,
            )
            if successful_search is None:
                raise LaundryBasketNotFound(attempts=self.basket_search_attempts)
            if self.is_simulated:
                self.perceived_basket = self.add_seen_basket(
                    world=world, world_T_basket=successful_search.seen_basket_pose
                )
            else:
                self.perceived_basket = successful_search.found_basket
            if self.perceived_basket is None:
                raise LaundryBasketNotFound(attempts=self.basket_search_attempts)
            if self.perceived_basket.laundry is None:
                self.add_unseen_laundry(basket=self.perceived_basket)
        super().perform_plan(world)

    def add_seen_basket(self, *, world: World, world_T_basket: Pose) -> LaundryBasket:
        """
        Put a basket without collision geometry, which the simulation leaves out, where
        RoboKudo's doing-laundry engine answered that it saw the basket.

        :param world: The world the plan acts in.
        :param world_T_basket: The pose the engine answered with, relative to the root
            of `world`.
        :return: The basket placed there.
        """
        body = BodySpecification(
            name=SceneBody.SEEN_LAUNDRY_BASKET.value,
            connection_specification=Connection6DoFSpecification(),
        ).spawn(world, parent_T_self=world_T_basket.homogeneous_matrix)
        basket = LaundryBasket(root=body)
        with world.modify_world():
            world.add_semantic_annotation(basket)
        return basket

    def add_unseen_laundry(self, *, basket: LaundryBasket) -> None:
        """
        Put a cloth without collision geometry into ``basket``, standing for the laundry
        whose shape perception does not know, for RoboKudo to record its pinch on.

        :param basket: The basket RoboKudo found.
        """
        world = basket._world
        laundry = BodySpecification(name=f"{basket.name.name}_laundry").spawn(
            world, parent=basket.root
        )
        with world.modify_world():
            world.add_semantic_annotation(
                Cloth(root=laundry, pinch_depth=self.pinch_depth)
            )

    @called_positionally
    def build_basket_search_statechart(self, context: StatechartContext) -> Statechart:
        """
        Park the arm, lower the torso and search the floor in front of the washing
        machine for the basket with RoboKudo's doing-laundry engine, see
        :meth:`build_basket_search`.

        :param context: The context the statechart runs in.
        :return: The statechart searching for the basket.
        """
        hsrb = context.require_extension(extension_type=RobotAccess).robot
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    ParkArmsAction(arms=hsrb.all_arms),
                    MoveTorsoAction(torso_state=TorsoState.LOW),
                    self.build_basket_search(world=context.world),
                ]
            )
        )
        return statechart

    @called_positionally
    def build_statechart(self, context: StatechartContext) -> Statechart:
        """
        Park the arm and lower the torso, drive in front of the basket, look into it,
        lift a T-shirt out of it, see :meth:`build_t_shirt_lift`, and drop it on the
        desk, see :meth:`build_drop_on_desk`. A run without perception acts on the
        basket of the scene; a run with perception on the basket RoboKudo found.
        """
        hsrb = context.require_extension(extension_type=RobotAccess).robot
        [arm] = hsrb.all_arms
        if self.perceives_with_robokudo:
            basket = self.perceived_basket
        else:
            [basket] = context.world.get_semantic_annotations_by_type(LaundryBasket)
        letting_go_in_the_world_model = []
        if self.perceives_with_robokudo:
            letting_go_in_the_world_model = [
                MoveBranch(
                    branch_root=basket.laundry.root, new_parent=context.world.root
                )
            ]
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    ParkArmsAction(arms=hsrb.all_arms),
                    MoveTorsoAction(torso_state=TorsoState.LOW),
                    NavigateAction(
                        planar_goal_pose=self.standing_pose(basket=basket, robot=hsrb)
                    ),
                    LookAtAction(look_target=Pose(reference_frame=basket.root)),
                    *self.build_t_shirt_lift(
                        world=context.world, basket=basket, arm=arm
                    ),
                    self.build_drop_on_desk(world=context.world, arm=arm),
                    *letting_go_in_the_world_model,
                    ParkArmsAction(arms=[arm]),
                ]
            )
        )
        return statechart

    def build_t_shirt_lift(
        self, *, world: World, basket: LaundryBasket, arm: Arm
    ) -> list[StatechartNode]:
        """
        :param world: The world the plan is performed in.
        :param basket: The basket to lift a T-shirt out of.
        :param arm: The arm lifting it.
        :return: The steps lifting a T-shirt: a run without perception assumes the pinch
            on the top T-shirt, a simulated run with perception lifts the laundry by the
            pinch RoboKudo finds, and a real run lifts a single T-shirt, weighed on the
            wrist, see :meth:`build_single_t_shirt_lift`.
        """
        if not self.perceives_with_robokudo:
            [top_t_shirt] = [
                t_shirt
                for t_shirt in world.get_semantic_annotations_by_type(TShirt)
                if t_shirt.root.name.name == SceneBody.TOP_T_SHIRT
            ]
            return [
                AssumedLaundryGrasp(t_shirt=top_t_shirt),
                self.build_pick_up(laundry=top_t_shirt, arm=arm),
            ]
        if self.is_simulated:
            return [
                LaundryGraspPerception(laundry=basket.laundry),
                self.build_pick_up(laundry=basket.laundry, arm=arm),
            ]
        return [
            RetareForceTorqueSensor(
                retare_service=HSRB.wrist_wrench_compensation.retare_service
            ),
            self.build_single_t_shirt_lift(basket=basket, arm=arm),
        ]

    def standing_pose(self, *, basket: LaundryBasket, robot: AbstractRobot) -> Pose2D:
        """
        :param basket: The basket to take the laundry out of.
        :param robot: The robot taking it out.
        :return: Where the robot's base stands to take the laundry out:
            :attr:`standing_distance` from the middle of the basket towards where the
            base stands now, facing the basket.
        """
        basket_position = basket.root.global_pose
        base_position = robot.mobile_base.root.global_pose
        towards_robot = np.array(
            [
                float(base_position.x) - float(basket_position.x),
                float(base_position.y) - float(basket_position.y),
            ]
        )
        towards_robot /= np.linalg.norm(towards_robot)
        x, y = (
            np.array([float(basket_position.x), float(basket_position.y)])
            + self.standing_distance * towards_robot
        )
        return Pose2D.from_xy_yaw(
            x=x,
            y=y,
            yaw=math.atan2(-towards_robot[1], -towards_robot[0]),
            reference_frame=basket._world.root,
        )

    def build_drop_on_desk(self, *, world: World, arm: Arm) -> Sequence:
        """
        :param world: The world holding the desk.
        :param arm: The arm holding the T-shirt.
        :return: A node driving in front of the desk, holding the T-shirt
            :attr:`drop_height` above it, the hand pointing down, and opening the hand.
        """
        [desk] = world.get_semantic_annotations_by_type(Desk)
        return Sequence(
            nodes=[
                NavigateAction(
                    planar_goal_pose=Pose2D.from_xy_yaw(
                        x=self.desk_standing_distance,
                        yaw=math.pi,
                        reference_frame=desk.root,
                    )
                ),
                MoveManipulatorAction(
                    arm=arm,
                    goal_pose=arm.end_effector.tool_frame_goal_for_grasp(
                        Pose.from_xyz_rpy(
                            x=self.drop_distance_into_desk,
                            z=self.drop_height,
                            pitch=math.pi / 2,
                            reference_frame=desk.root,
                        )
                    ),
                ),
                SetGripperAction(
                    gripper_configuration=arm.end_effector.default_configuration(
                        GripperState.OPEN
                    )
                ),
            ]
        )

    def build_pick_up(self, *, laundry: Cloth, arm: Arm) -> StatementNode:
        """
        :param laundry: The laundry whose pinch was recorded.
        :param arm: The arm lifting it.
        :return: A node lifting `laundry` out of the basket by its pinch, turned half a
            turn first, which the HSR reaches without turning its base, and closed once
            the fingers stall.
        """
        return StatementNode(
            statement=a(PickUpAction)(
                grasp_candidate=a(laundry.pinch_grasp, target_type=GraspCandidate)(
                    turned_about_approach=variable_from([True, False])
                ),
                arm=arm,
                approach_clearance=self.approach_clearance,
                retreat_distance=self.lift_height,
                tolerate_finger_stall=True,
            )
        )

    def build_single_t_shirt_lift(
        self, *, basket: LaundryBasket, arm: Arm
    ) -> RepeatUntil:
        """
        :param basket: The basket to lift a single T-shirt out of.
        :param arm: The arm lifting it.
        :return: A node that lets go of what the hand holds, finds a pinch on the laundry
            with RoboKudo, lifts the laundry by it and weighs it on the wrist, again from
            letting go while it weighs more than :attr:`lifted_weight_limit`, at most
            :attr:`pick_up_attempts` times.
        """
        laundry = basket.laundry
        attempt = Sequence(
            nodes=[
                SetGripperAction(
                    gripper_configuration=arm.end_effector.default_configuration(
                        GripperState.OPEN
                    )
                ),
                MoveBranch(branch_root=laundry.root, new_parent=basket.root),
                ParkArmsAction(arms=[arm]),
                LaundryGraspPerception(laundry=laundry),
                self.build_pick_up(laundry=laundry, arm=arm),
                AverageForceLimit(
                    topic_name=HSRB.wrist_wrench_compensation.compensated_topic_name,
                    force_limit=self.lifted_weight_limit,
                ),
            ]
        )
        return RepeatUntil(
            task=attempt,
            stop_retry_monitor=CountNodeResets(
                node=attempt, target=self.pick_up_attempts - 1
            ),
        )

    def build_basket_search(self, *, world: World) -> Sequence:
        """
        :param world: The world the plan is performed in.
        :return: A node driving :attr:`basket_search_standing_distance` in front of the
            washing machine, facing it, and looking at one of
            :attr:`basket_search_spots` after another, asking RoboKudo for the basket at
            each, until it was found, at most :attr:`basket_search_attempts` times
            through all spots. The asking nodes are kept as :attr:`basket_searches`.
        """
        world_T_search_stand = (
            self.washing_machine_pose
            @ HomogeneousTransformationMatrix.from_xyz_rpy(
                x=-self.basket_search_standing_distance
            )
        ).pose
        self.basket_searches = [
            LaundryBasketPerception(waits_for_recorded_basket=not self.is_simulated)
            for _ in self.basket_search_spots
        ]
        sweep = TryInOrder(
            nodes=[
                Sequence(
                    nodes=[
                        LookAtAction(
                            look_target=Pose(
                                position=self.washing_machine_pose @ spot,
                                reference_frame=world.root,
                            )
                        ),
                        search,
                    ]
                )
                for spot, search in zip(self.basket_search_spots, self.basket_searches)
            ]
        )
        return Sequence(
            nodes=[
                NavigateAction(
                    planar_goal_pose=Pose2D.from_xy_yaw(
                        x=float(world_T_search_stand.x),
                        y=float(world_T_search_stand.y),
                        yaw=float(world_T_search_stand.yaw),
                        reference_frame=world.root,
                    )
                ),
                RepeatUntil(
                    task=sweep,
                    stop_retry_monitor=CountNodeResets(
                        node=sweep, target=self.basket_search_attempts - 1
                    ),
                ),
            ]
        )

    def tear_down(self) -> None:
        """
        :meth:`RobotDemonstration.tear_down`, after the world stopped being served.
        """
        if self.world_server is not None:
            self.world_server.close()
            self.world_server = None
        if self.world_synchronizer is not None:
            self.world_synchronizer.close()
            self.world_synchronizer = None
        super().tear_down()

    @called_positionally
    def build_simulation(self, world: World) -> MujocoSim:
        """
        :meth:`RobotDemonstration.build_simulation`, with the friction settings that let
        the hand hold a T-shirt.
        """
        return MujocoSim(
            world=world,
            headless=self.headless,
            cone=self.friction_cone,
            impratio=self.impedance_ratio,
            noslip_iterations=self.no_slip_iterations,
        )


def main(
    headless: bool = False,
    executor_type: type[PlanExecutor] = GraspWeldingPlanExecutor,
) -> World:
    """
    Run the demonstration.

    :param headless: Whether the physics of a simulated run steps without a viewer, and
        RoboKudo without its windows.
    :param executor_type: The executor running the plan, which decides whether it drives
        the real HSR or simulates it. A physically simulated run perceives with
        RoboKudo's doing-laundry engine through the HSR's simulated head camera.
    :return: The world the T-shirt was lifted in.
    """
    simulated_perception = None
    if issubclass(executor_type, PhysicallySimulatedPlanExecutor):
        simulated_perception = RoboKudoSimulatedPerception(
            analysis_engine=AnalysisEngineProcess(
                analysis_engine=AnalysisEngineModule.DOING_LAUNDRY,
                shows_views=not headless,
            )
        )
    return LaundryBasketDemonstration(
        headless=headless,
        executor_type=executor_type,
        simulated_perception=simulated_perception,
    ).run()


if __name__ == "__main__":
    main()
