"""
The HSR tidies up in the lab: it puts the cereal on the cupboard's second last layer as
:mod:`demo_lab_cereal_to_shelf` does, drops the chips from the dining table into the
trash can, and brings the milk from the cupboard to the table.

Run it from this folder::

    python demo_lab_tidy_up.py
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from enum import StrEnum

import numpy as np
from coraplex.plans.executors import KinematicallySimulatedPlanExecutor
from coraplex.querying.grasp_closeness import GraspsByCloseness
from coraplex.robot_plans.actions.core.navigation import NavigateAction
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from coraplex.robot_plans.actions.core.placing import PlaceAction
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction, ParkArmsAction
from demo_lab_cereal_to_shelf import (
    GraspApproach,
    LabCerealShelvingDemonstration,
    SceneBody,
    SpotOnSurface,
)
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Point3,
    Pose,
    Pose2D,
)
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.semantic_annotations.semantic_annotations import Pringles
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from coraplex.plans.executors import PlanExecutor
    from cramph.node import StatechartNode
    from demo_lab_cereal_to_shelf import LayerFront
    from krrood.entity_query_language.query.match import Match
    from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
    from semantic_digital_twin.robots.robot_parts import Arm
    from semantic_digital_twin.semantic_annotations.semantic_annotations import TrashCan
    from semantic_digital_twin.world import World

# %% the scene


class TidyUpBody(StrEnum):
    """
    The names of the scene's bodies and annotations the tidying up acts on beyond those
    of :class:`~demo_lab_cereal_to_shelf.SceneBody`.
    """

    CHIPS = "chips"
    """
    The chips can standing beside the cereal, which the plan throws away.
    """

    TRASH_CAN = "trash_can"
    """
    The trash can the chips are dropped into, on the other side of the middle wall.
    """


@dataclass
class CylinderSize:
    """
    The size of an upright cylinder.
    """

    diameter: float
    """
    The diameter of the cylinder, in meters.
    """

    height: float
    """
    The height of the cylinder, in meters.
    """


# %% the demonstration


@dataclass(kw_only=True)
class LabTidyUpDemonstration(LabCerealShelvingDemonstration):
    """
    The HSR tidies up in the lab: after putting the cereal on the shelf as
    :class:`~demo_lab_cereal_to_shelf.LabCerealShelvingDemonstration` does, it drops the
    chips from the dining table into the trash can and brings the milk from the shelf to
    the table.
    """

    ros_node_name: str = "hsr_lab_tidy_up_demo"
    """
    Name of the node this demonstration registers.
    """

    chips_start: SpotOnSurface = field(
        default_factory=lambda: SpotOnSurface(x=0.2, y=-0.425, yaw=np.pi / 2)
    )
    """
    Where the chips stand on the dining table before the plan begins: beside the cereal,
    at the same short edge.
    """

    chips_size: CylinderSize = field(
        default_factory=lambda: CylinderSize(diameter=0.075, height=0.23)
    )
    """
    The size of the chips can, about that of a Pringles can.
    """

    milk_target: SpotOnSurface = field(
        default_factory=lambda: SpotOnSurface(x=0.0, y=-0.425, yaw=np.pi / 2)
    )
    """
    Where the milk is set down on the dining table: where the cereal stood. Its yaw is
    the way the robot faces the table there; the milk is turned to suit the hand.
    """

    trash_approach_yaw: float = np.pi / 2
    """
    Which way the robot faces the trash can to drop the chips into it, as a yaw in the
    trash can's frame: from the room's side, the only one with room for the base.
    """

    drop_clearance: float = 0.05
    """
    How far above the trash can's rim the bottom of the chips is when they are let go,
    in meters.
    """

    middle_wall_passage: Point3 = field(default_factory=lambda: Point3(2.4, 3.0, 0.0))
    """
    Where in the kitchen the robot passes the free end of the wall between the dining
    table and the trash can, on its way to the trash can and back.
    """

    def populate_scene(self, world: World) -> None:
        """
        Differs from :meth:`LabCerealShelvingDemonstration.populate_scene` in also standing
        the chips on the dining table.
        """
        super().populate_scene(world)
        table = world.get_semantic_annotation_by_name(SceneBody.DINING_TABLE).root
        self.chips_start.spawn_object(
            Pringles.get_annotation_specification(
                name=TidyUpBody.CHIPS,
                root_specification=BodySpecification.cylinder(
                    TidyUpBody.CHIPS,
                    width=self.chips_size.diameter,
                    height=self.chips_size.height,
                    connection_specification=Connection6DoFSpecification(),
                ),
            ),
            table,
        )

    def create_steps(self, *, world: World, arm: Arm) -> list[StatechartNode | Match]:
        """
        Differs from :meth:`LabCerealShelvingDemonstration.create_steps` in going on to drop
        the chips into the trash can and, if there is milk on the layer, to bring it to the
        table.
        """
        steps = [
            *super().create_steps(world=world, arm=arm),
            *self.create_chips_disposal_steps(world=world, arm=arm),
        ]
        if self.milk_on_layer is not None:
            steps.extend(
                self.create_milk_fetching_steps(
                    world=world, front=self.find_layer_front(world), arm=arm
                )
            )
        return steps

    def create_chips_disposal_steps(
        self, *, world: World, arm: Arm
    ) -> list[StatechartNode]:
        """
        :param world: The world the plan is built in.
        :param arm: The arm that carries the chips.
        :return: The steps taking the chips from the table by the grasp closest to where
            the robot stands there, driving past the middle wall to the trash can and
            letting go of the chips over its opening.
        """
        chips = world.get_semantic_annotation_by_name(TidyUpBody.CHIPS)
        taking_pose = self.compute_reaching_pose(target_pose=chips.root.global_pose)
        [grasp] = GraspsByCloseness(
            graspable=chips, standing_position=taking_pose, number_of_grasps=1
        )()
        trash_can = world.get_semantic_annotation_by_name(TidyUpBody.TRASH_CAN)
        dropping_pose = self.compute_reaching_pose(
            target_pose=world.transform(
                Pose.from_xyz_rpy(
                    yaw=self.trash_approach_yaw, reference_frame=trash_can.root
                ),
                world.root,
            )
        )
        return [
            *self.create_taking_steps(standing_pose=taking_pose, grasp=grasp, arm=arm),
            NavigateAction(
                planar_goal_pose=self.compute_passage_pose(next_stop=dropping_pose)
            ),
            NavigateAction(planar_goal_pose=dropping_pose),
            MoveTorsoAction(torso_state=TorsoState.HIGH),
            PlaceAction(
                arm=arm,
                graspable=chips,
                goal_pose=self.compute_drop_pose(trash_can, grasp),
            ),
            ParkArmsAction(arms=[arm]),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    def create_milk_fetching_steps(
        self, *, world: World, front: LayerFront, arm: Arm
    ) -> list[StatechartNode]:
        """
        :param world: The world the plan is built in.
        :param front: The front of the layer the milk stands on.
        :param arm: The arm that carries the milk.
        :return: The steps driving back past the middle wall to the cupboard, taking the
            milk from the layer by the grasp closest to where the robot stands there, and
            setting it down on the dining table at :attr:`milk_target`.
        """
        milk = world.get_semantic_annotation_by_name(SceneBody.MILK)
        lining_up_pose = front.compute_standing_pose(
            distance=self.shelf_lining_up_distance
        )
        shelf_standing_pose = front.compute_standing_pose(
            distance=self.shelf_standing_distance
        )
        [grasp] = GraspsByCloseness(
            graspable=milk, standing_position=shelf_standing_pose, number_of_grasps=1
        )()
        table = world.get_semantic_annotation_by_name(SceneBody.DINING_TABLE).root
        setting_down_pose = self.compute_reaching_pose(
            target_pose=world.transform(
                Pose.from_xyz_rpy(
                    x=self.milk_target.x,
                    y=self.milk_target.y,
                    yaw=self.milk_target.yaw,
                    reference_frame=table,
                ),
                world.root,
            )
        )
        milk_on_table = replace(
            self.milk_target,
            yaw=GraspApproach(grasp).compute_object_yaw(self.milk_target.yaw),
        ).compute_resting_pose(table, milk.root)
        return [
            NavigateAction(
                planar_goal_pose=self.compute_passage_pose(next_stop=lining_up_pose)
            ),
            NavigateAction(planar_goal_pose=lining_up_pose),
            NavigateAction(planar_goal_pose=shelf_standing_pose),
            PickUpAction(grasp_candidate=grasp, arm=arm),
            ParkArmsAction(arms=[arm]),
            NavigateAction(planar_goal_pose=lining_up_pose),
            NavigateAction(planar_goal_pose=setting_down_pose),
            MoveTorsoAction(torso_state=TorsoState.HIGH),
            PlaceAction(
                arm=arm,
                graspable=milk,
                goal_pose=world.transform(milk_on_table, world.root),
            ),
            ParkArmsAction(arms=[arm]),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    def compute_drop_pose(self, trash_can: TrashCan, grasp: GraspCandidate) -> Pose:
        """
        :param trash_can: The trash can the held object is dropped into.
        :param grasp: The grasp the object is held by.
        :return: Where the object is let go of, in the world frame: upright over the
            middle of the opening with its lowest point :attr:`drop_clearance` above the
            rim, and turned so that the hand holding it points along
            :attr:`trash_approach_yaw`.
        """
        world = trash_can._world
        over_the_opening = SpotOnSurface(
            x=0.0,
            y=0.0,
            yaw=GraspApproach(grasp).compute_object_yaw(self.trash_approach_yaw),
        )
        on_the_rim = over_the_opening.compute_resting_pose(
            trash_can.root, grasp.graspable.root
        )
        return world.transform(
            (
                HomogeneousTransformationMatrix.from_xyz_rpy(
                    z=self.drop_clearance, reference_frame=trash_can.root
                )
                @ on_the_rim.homogeneous_matrix
            ).pose,
            world.root,
        )

    def compute_passage_pose(self, *, next_stop: Pose2D) -> Pose2D:
        """
        :param next_stop: Where the robot drives on to, in the map frame.
        :return: Where the robot's base passes :attr:`middle_wall_passage`, facing
            ``next_stop``, in the map frame.
        """
        passage_x, passage_y = (self.map_T_scene @ self.middle_wall_passage).to_np()[:2]
        next_x, next_y = float(next_stop.x), float(next_stop.y)
        return Pose2D.from_xy_yaw(
            x=float(passage_x),
            y=float(passage_y),
            yaw=float(np.arctan2(next_y - passage_y, next_x - passage_x)),
            reference_frame=next_stop.reference_frame,
        )


def main(
    executor_type: type[PlanExecutor] = KinematicallySimulatedPlanExecutor,
    collision_avoidance: bool = True,
    debug: bool = False,
    headless: bool = False,
) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :param collision_avoidance: Whether the statechart avoids collisions.
    :param debug: Whether to run in debug mode, publishing every copy of the world a
        candidate is tried in.
    :param headless: Whether the physics runs without a viewer.
    :return: The world the demonstration tidied up.
    """
    return LabTidyUpDemonstration(
        executor_type=executor_type,
        collision_avoidance=collision_avoidance,
        debug=debug,
        headless=headless,
    ).run()


if __name__ == "__main__":
    main()
