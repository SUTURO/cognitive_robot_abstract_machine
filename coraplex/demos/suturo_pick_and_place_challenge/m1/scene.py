"""
The kitchen of the pick-and-place challenge: the objects the demonstrations stand on its
tables and shelf layers, the cupboard opened with its layers at the heights of the
RoboCup lab, and the trash can beside the dining table.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import StrEnum
from pathlib import Path

import mujoco
import numpy as np
import trimesh
from coraplex.plans.executors import SimulatedPlanExecutor
from krrood.patterns.called_positionally import called_positionally
from krrood.patterns.path_enumeration import PathEnumeration
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Pose,
    Pose2D,
)
from semantic_digital_twin.adapters.multi_sim import MujocoSim
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    DishwasherTab,
    Pringles,
    ShelfLayer,
    TomatoSoup,
    TrashCan,
)
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.world_description.connections import (
    Connection6DoF,
    FixedConnection,
)
from semantic_digital_twin.world_description.contact import ContactParameters
from semantic_digital_twin.world_description.geometry import Cylinder, Mesh
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from typing_extensions import TYPE_CHECKING

from perception.robot.shelf_ontology import BreakfastCereal, BreakfastMilk, Soda

if TYPE_CHECKING:
    from semantic_digital_twin.semantic_annotations.mixins import (
        HasRootBody,
        IsGraspable,
    )
    from semantic_digital_twin.specifications.semantic_annotations import (
        SemanticAnnotationWithRootSpecification,
    )
    from semantic_digital_twin.world import World
    from semantic_digital_twin.world_description.world_entity import Body

# %% the kitchen


class ResourceDirectory(PathEnumeration):
    """
    The folders of the coraplex resources the demo reads, found relative to this file.
    """

    OBJECTS = Path(__file__).resolve().parents[3] / "resources" / "objects"
    """
    The meshes of household objects.
    """


class SceneFile(PathEnumeration):
    """
    The meshes of the objects the demo adds to the kitchen.
    """

    CEREAL = ResourceDirectory.OBJECTS / "breakfast_cereal.stl"
    MILK = ResourceDirectory.OBJECTS / "milk.stl"
    SODA = ResourceDirectory.OBJECTS / "Static_CokeBottle.stl"
    DISHWASHER_TAB = ResourceDirectory.OBJECTS / "dishwasher_tab.stl"


class KitchenFurniture(StrEnum):
    """
    The furniture of the kitchen the demonstrations rely on, named as the kitchen names
    its annotations.
    """

    DINING_TABLE = "dining_table"
    """
    The dining table, in the room behind the middle wall.
    """

    CUPBOARD = "cupboard"
    """
    The cupboard with shelf layers behind two doors, in the room of the dining table.
    """

    CUPBOARD_SHELF_LAYER = "cupboard_shelf"
    """
    The beginning of the names of the shelf layers added to the cupboard, as the kitchen
    names its own.
    """

    COFFEE_TABLE = "coffee_table"
    """
    The low table in front of the sofa in the living room, the small table of the
    challenge.
    """

    COUNTER_TOP = "counter_top"
    """
    The worktop above the dishwasher, on which the dishwasher tab lies.
    """

    DISHWASHER = "dishwasher"
    """
    The dishwasher under the counter, whose door folds down into the room.
    """

    TRASH_CAN = "trash_can"
    """
    The trash can, which :class:`KitchenScene` moves beside the dining table.
    """

    @property
    def spoken_name(self) -> str:
        """
        The furniture as the robot says it, such as "dining table".
        """
        return self.value.replace("_", " ")


class ChallengeObject(StrEnum):
    """
    The names of the objects of the challenge's setup.
    """

    CEREAL = "cereal"
    MILK = "milk"
    FANTA = "fanta"
    CHIPS = "chips"
    SOUP = "soup"
    COLA = "cola"
    DISHWASHER_TAB = "dishwasher_tab"

    @property
    def spoken_name(self) -> str:
        """
        The object as the robot says it, such as "dishwasher tab".
        """
        return self.value.replace("_", " ")


# %% objects standing on surfaces


@dataclass(kw_only=True)
class SpotOnSurface:
    """
    A spot on the top of a horizontal surface where an object stands upright, in the
    frame of the surface's body.
    """

    x: float
    """
    Where the object stands along the x axis of the surface's body, in meters.
    """

    y: float
    """
    Where the object stands along the y axis of the surface's body, in meters.
    """

    yaw: float = 0.0
    """
    Which way the object faces, about the z axis of the surface's body.
    """

    def compute_resting_pose(self, *, surface: Body, body: Body) -> Pose:
        """
        :param surface: The body whose top the object stands on.
        :param body: The body of the object.
        :return: The pose of ``body`` in the frame of ``surface`` at which its lowest
            point rests on the top of ``surface``.
        """
        surface_box = surface.collision.as_bounding_box_collection_in_frame(
            surface
        ).bounding_box()
        body_box = body.collision.as_bounding_box_collection_in_frame(
            body
        ).bounding_box()
        return Pose.from_xyz_rpy(
            x=self.x,
            y=self.y,
            z=surface_box.max_z - body_box.min_z,
            yaw=self.yaw,
            reference_frame=surface,
        )

    def spawn_object(
        self, *, specification: SemanticAnnotationWithRootSpecification, surface: Body
    ) -> HasRootBody:
        """
        :param specification: The object to spawn, its root free to move.
        :param surface: The body whose top the object stands on.
        :return: The object, spawned standing on ``surface`` at this spot, with the
            contacts a gripper holds it by.
        """
        world = surface._world
        standing_object = specification.spawn(world)
        ContactParameters.create_for_grasped_object().apply_to([standing_object.root])
        standing_object.root.parent_connection.origin = world.transform(
            self.compute_resting_pose(surface=surface, body=standing_object.root),
            world.root,
        ).homogeneous_matrix
        return standing_object


@dataclass(kw_only=True)
class ObjectPlacement(ABC):
    """
    An object the demo adds to the kitchen, and where it stands.
    """

    annotation_type: type[IsGraspable]
    """
    The class of the object in the ontology.
    """

    body_name: StrEnum
    """
    The name of the object's body.

    .. note:: Giskard cannot import the enum of a demonstration, so the body is named
        with the member's :attr:`value`.
    """

    spot: SpotOnSurface
    """
    Where the object stands on its surface.
    """

    @abstractmethod
    def create_body_specification(self) -> BodySpecification:
        """
        :return: The body of the object, free to move.
        """

    def spawn_on_surface(self, *, surface: Body) -> HasRootBody:
        """
        :param surface: The body whose top the object stands on.
        :return: The object, spawned free to move at :attr:`spot` on ``surface``.
        """
        return self.spot.spawn_object(
            specification=self.annotation_type.get_annotation_specification(
                name=self.body_name.value,
                root_specification=self.create_body_specification(),
            ),
            surface=surface,
        )


@dataclass(kw_only=True)
class MeshPlacement(ObjectPlacement):
    """
    An object whose body is a mesh, which it both looks like and collides as.
    """

    mesh_file: SceneFile
    """
    The mesh of the object.
    """

    def create_body_specification(self) -> BodySpecification:
        return BodySpecification.mesh(
            self.body_name.value,
            str(self.mesh_file),
            connection_specification=Connection6DoFSpecification(),
        )


@dataclass(kw_only=True)
class CanPlacement(ObjectPlacement):
    """
    A can, which looks like a cylinder and collides as a prism around that cylinder.

    MuJoCo keeps a cylinder standing on a box from resting flat, so the can would tip
    over on a table; a prism stands still on it.
    """

    diameter: float
    """
    The diameter of the can, in meters.
    """

    height: float
    """
    The height of the can, in meters.
    """

    collision_sections: int = 16
    """
    How many flat sides the prism has that stands in for the can in collisions.
    """

    def create_body_specification(self) -> BodySpecification:
        collision_prism = Mesh.from_trimesh(
            trimesh.creation.cylinder(
                radius=self.diameter / 2,
                height=self.height,
                sections=self.collision_sections,
            )
        )
        return BodySpecification(
            self.body_name.value,
            ShapeCollection([collision_prism]),
            visual_shapes=Cylinder(
                width=self.diameter, height=self.height
            ).as_shape_collection(),
            connection_specification=Connection6DoFSpecification(),
        )


# %% the setup of the kitchen


@dataclass(kw_only=True)
class ShelfLayerView:
    """
    A shelf layer of the cupboard, and how the robot raises its torso to look at it.
    """

    height: float
    """
    How high above the floor the top of the shelf layer lies, in meters.
    """

    torso_state: TorsoState
    """
    How far the robot raises its torso while it looks at the shelf layer.
    """


@dataclass(kw_only=True)
class KitchenScene:
    """
    What a demonstration adds to the kitchen and changes in it: the objects on the
    tables and the shelf layers, the cupboard's layers and where the trash can stands.
    """

    table_objects: dict[KitchenFurniture, list[ObjectPlacement]]
    """
    The objects standing on each table, in the frame of the table's top.
    """

    shelf_objects: list[list[ObjectPlacement]]
    """
    The objects standing on each shelf layer of :attr:`shelf_layer_views`, from the
    lowest layer up.
    """

    shelf_layer_views: list[ShelfLayerView] = field(
        default_factory=lambda: [
            ShelfLayerView(height=0.10, torso_state=TorsoState.LOW),
            ShelfLayerView(height=0.54, torso_state=TorsoState.LOW),
            ShelfLayerView(height=1.06, torso_state=TorsoState.MID),
            ShelfLayerView(height=1.47, torso_state=TorsoState.HIGH),
        ]
    )
    """
    The shelf layers of the cupboard, as in the IKEA cupboard of the RoboCup lab, from
    the lowest up; :meth:`arrange_cupboard` puts the kitchen's layers at their heights.
    """

    trash_can_spot: Pose2D = field(
        default_factory=lambda: Pose2D.from_xy_yaw(x=2.4, y=4.85)
    )
    """
    Where the trash can stands: in the office, against the middle wall just south of the
    dining table, with room east of it for the robot.
    """

    @classmethod
    def create_challenge_setup(cls) -> KitchenScene:
        """
        :return: The setup of the challenge: cereal and milk on the small table, a
            Fanta, chips and a soup can on the dining table, a dishwasher tab on the
            counter beside the dishwasher, and a cola on an otherwise empty shelf.
        """
        return cls(
            table_objects={
                KitchenFurniture.COFFEE_TABLE: [
                    MeshPlacement(
                        annotation_type=BreakfastCereal,
                        body_name=ChallengeObject.CEREAL,
                        mesh_file=SceneFile.CEREAL,
                        spot=SpotOnSurface(x=0.0, y=-0.15),
                    ),
                    MeshPlacement(
                        annotation_type=BreakfastMilk,
                        body_name=ChallengeObject.MILK,
                        mesh_file=SceneFile.MILK,
                        spot=SpotOnSurface(x=0.0, y=0.15),
                    ),
                ],
                KitchenFurniture.DINING_TABLE: [
                    MeshPlacement(
                        annotation_type=Soda,
                        body_name=ChallengeObject.FANTA,
                        mesh_file=SceneFile.SODA,
                        spot=SpotOnSurface(x=0.15, y=-0.3, yaw=np.pi),
                    ),
                    CanPlacement(
                        annotation_type=Pringles,
                        body_name=ChallengeObject.CHIPS,
                        diameter=0.075,
                        height=0.23,
                        spot=SpotOnSurface(x=0.15, y=0.0, yaw=np.pi),
                    ),
                    CanPlacement(
                        annotation_type=TomatoSoup,
                        body_name=ChallengeObject.SOUP,
                        diameter=0.067,
                        height=0.101,
                        spot=SpotOnSurface(x=0.15, y=0.3, yaw=np.pi),
                    ),
                ],
                KitchenFurniture.COUNTER_TOP: [
                    MeshPlacement(
                        annotation_type=DishwasherTab,
                        body_name=ChallengeObject.DISHWASHER_TAB,
                        mesh_file=SceneFile.DISHWASHER_TAB,
                        spot=SpotOnSurface(x=-0.19, y=0.575),
                    ),
                ],
            },
            shelf_objects=[
                [],
                [
                    MeshPlacement(
                        annotation_type=Soda,
                        body_name=ChallengeObject.COLA,
                        mesh_file=SceneFile.SODA,
                        spot=SpotOnSurface(x=0.0, y=-0.2),
                    )
                ],
                [],
                [],
            ],
        )

    def is_populated_in(self, *, world: World) -> bool:
        """
        :param world: A world holding the kitchen.
        :return: Whether every object of :attr:`table_objects` and :attr:`shelf_objects`
            is in ``world``.
        """
        return all(
            world.is_kinematic_structure_entity_in_world_by_name(placement.body_name)
            for placements in [*self.table_objects.values(), *self.shelf_objects]
            for placement in placements
        )

    def populate(self, *, world: World) -> None:
        """
        Moves the trash can to :attr:`trash_can_spot`, stands :attr:`table_objects` on
        their tables and opens the cupboard with its layers at
        :attr:`shelf_layer_views`, holding :attr:`shelf_objects`.

        :param world: The kitchen, which holds no robot yet.
        """
        self.move_trash_can(world=world)
        for furniture, placements in self.table_objects.items():
            table = world.get_semantic_annotation_by_name(furniture)
            for placement in placements:
                placement.spawn_on_surface(surface=table.root)
        self.arrange_cupboard(world=world)
        layers = self.find_shelf_layers(world=world)
        for layer, placements in zip(layers, self.shelf_objects):
            for placement in placements:
                shelf_object = placement.spawn_on_surface(surface=layer.root)
                with world.modify_world():
                    layer.add_object(shelf_object)

    def move_trash_can(self, *, world: World) -> None:
        """
        Moves the trash can of the kitchen to :attr:`trash_can_spot`.

        :param world: The scene, which holds no robot yet.
        """
        [trash_can] = world.get_semantic_annotations_by_type(TrashCan)
        with world.modify_world():
            world.remove_connection(trash_can.root.parent_connection)
            world.add_connection(
                FixedConnection(
                    parent=world.root,
                    child=trash_can.root,
                    parent_T_connection_expression=self.compute_floor_transform(
                        spot=self.trash_can_spot, body=trash_can.root
                    ),
                )
            )

    def arrange_cupboard(self, *, world: World) -> None:
        """
        Opens the cupboard's doors wide and puts its shelf layers at the heights of
        :attr:`shelf_layer_views`, adding the layers the kitchen lacks, each with its
        supporting surface.

        :param world: The scene, which holds no robot yet.
        """
        cupboard = world.get_semantic_annotation_by_name(KitchenFurniture.CUPBOARD)
        for door in cupboard.doors:
            # The kitchen builds its doors closed, at zero.
            limits = door.movable_joint.dof.limits
            door.movable_joint.position = max(
                limits.lower.position, limits.upper.position, key=abs
            )
        layers = self.find_shelf_layers(world=world)
        with world.modify_world():
            for layer_index in range(len(layers), len(self.shelf_layer_views)):
                added_layer = ShelfLayer.create_with_new_body_in_world(
                    world=world,
                    name=f"{KitchenFurniture.CUPBOARD_SHELF_LAYER}_{layer_index}",
                    world_root_T_self=cupboard.root.global_pose.homogeneous_matrix,
                    scale=layers[0].scale,
                )
                cupboard.add_object(added_layer)
                layers.append(added_layer)
        cupboard_center_height = float(cupboard.root.global_pose.z)
        with world.modify_world():
            for layer, view in zip(layers, self.shelf_layer_views):
                world.remove_connection(layer.root.parent_connection)
                world.add_connection(
                    FixedConnection(
                        parent=cupboard.root,
                        child=layer.root,
                        parent_T_connection_expression=HomogeneousTransformationMatrix.from_xyz_rpy(
                            z=view.height - layer.scale.z / 2 - cupboard_center_height,
                            reference_frame=cupboard.root,
                        ),
                    )
                )
        with world.modify_world():
            for layer in layers:
                layer.calculate_supporting_surface()

    @staticmethod
    def find_shelf_layers(*, world: World) -> list[ShelfLayer]:
        """
        :param world: The kitchen.
        :return: The shelf layers of the cupboard, from the lowest up.
        """
        cupboard = world.get_semantic_annotation_by_name(KitchenFurniture.CUPBOARD)
        return sorted(
            cupboard.get_objects_of_type(ShelfLayer),
            key=lambda layer: float(layer.root.global_pose.z),
        )

    @staticmethod
    def compute_floor_transform(
        *, spot: Pose2D, body: Body
    ) -> HomogeneousTransformationMatrix:
        """
        :param spot: Where on the floor `body` stands, and which way it faces.
        :param body: A body with collision geometry, standing upright.
        :return: The pose of `body` in the world frame that puts the bottom of its
            collision geometry onto the floor at `spot`.
        """
        world = body._world
        body_box = body.collision.as_bounding_box_collection_in_frame(
            body
        ).bounding_box()
        return HomogeneousTransformationMatrix.from_xyz_rpy(
            x=spot.x,
            y=spot.y,
            z=-body_box.min_z,
            yaw=spot.yaw,
            reference_frame=world.root,
        )


# %% demonstrations in the kitchen


@dataclass(kw_only=True)
class HasKitchenScene(ABC):
    """
    A :class:`~coraplex.demonstrations.RobotDemonstration` in the kitchen set up as its
    :attr:`scene` says, whose objects stand loose, moved by physics in a physically
    simulated run. Put it before the demonstration among the bases.
    """

    scene: KitchenScene
    """
    What the demonstration adds to the kitchen and changes in it.
    """

    scene_joints_movable: bool = False
    """
    Whether the joints of the scene can move, see
    :attr:`~coraplex.demonstrations.RobotDemonstration.scene_joints_movable`.

    Held still, the cupboard's doors stay as wide open as :meth:`populate_scene` leaves
    them.
    """

    friction_cone: mujoco.mjtCone = mujoco.mjtCone.mjCONE_ELLIPTIC
    """
    The friction cone the contacts use: the elliptic cone is the exact one, where the
    default pyramid only approximates it and lets a held box creep between the fingers.
    """

    impedance_ratio: float = 2.0
    """
    How much harder sliding is than pressing in: MuJoCo's own guidance for grasping with
    an elliptic cone.
    """

    @property
    def runs_in_simulation(self) -> bool:
        """
        Whether the plan is performed in a simulation rather than by the real robot.
        """
        return issubclass(self.executor_type, SimulatedPlanExecutor)

    @called_positionally
    def is_scene_populated(self, world: World) -> bool:
        """
        :param world: The world the controller serves.
        :return: Whether ``world`` holds the objects of :attr:`scene` already.
        """
        return self.scene.is_populated_in(world=world)

    @called_positionally
    def populate_scene(self, world: World) -> None:
        """
        Unlike :meth:`~coraplex.demonstrations.RobotDemonstration.populate_scene`, sets
        the kitchen up as :attr:`scene` says.
        """
        self.scene.populate(world=world)

    def build_simulated_world(self) -> World:
        """
        Build the world of
        :meth:`~coraplex.demonstrations.RobotDemonstration.build_simulated_world` with every
        free body, such as the objects on the shelf layers, hanging from the world's
        root, the only place physics lets a body move freely.
        """
        world = super().build_simulated_world()
        free_bodies = [
            connection.child
            for connection in world.get_connections_by_type(Connection6DoF)
            if connection.parent is not world.root
        ]
        with world.modify_world():
            for free_body in free_bodies:
                world.move_branch(free_body, world.root)
        return world

    @called_positionally
    def build_simulation(self, world: World) -> MujocoSim:
        """
        Build the physics of
        :meth:`~coraplex.demonstrations.RobotDemonstration.build_simulation` with the
        contacts of :attr:`friction_cone` and :attr:`impedance_ratio`.
        """
        return MujocoSim(
            world=world,
            headless=self.headless,
            cone=self.friction_cone,
            impratio=self.impedance_ratio,
        )
