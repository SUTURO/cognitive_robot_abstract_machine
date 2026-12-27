"""
The real HSR drives to one point on the laser map ``apartment_master1`` with the Pumas
navigation of the lab.

Start AMCL and Pumas on ``apartment_master1``, then a fresh Giskard, so it holds no
kitchen from an earlier run, then run it from this folder::

    source ~/ros_clean_env.sh
    python real_demo.py
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from coraplex.pumas_navigation import PumasPlanExecutor
from coraplex.robot_plans.actions.core.navigation import NavigateAction
from cramph.context import StatechartContext
from cramph.statechart import Statechart
from demo import IslandCornerDemonstration, main
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from semantic_digital_twin.world import World

# %% the demonstration


@dataclass(kw_only=True)
class MapPointDemonstration(IslandCornerDemonstration):
    """
    The HSR drives to :attr:`map_goal` and stops there, in a world without the kitchen.
    """

    map_goal: Pose2Dimensional = field(
        default_factory=lambda: Pose2Dimensional.from_xy_yaw(x=4.24, y=-0.858, yaw=np.pi / 2)
    )
    """
    Where the base drives to, in the map frame of ``apartment_master1``, facing north.
    """

    def is_scene_populated(self, *, world: World) -> bool:
        """
        Differs from :meth:`~demo.IslandCornerDemonstration.is_scene_populated` in
        always returning True, so the kitchen is never merged into the fetched world:

        the goal is given in the map frame, and Pumas avoids obstacles on its own laser
        map.
        """
        return True

    def build_statechart(self, *, context: StatechartContext) -> Statechart:
        """
        Differs from :meth:`~demo.IslandCornerDemonstration.build_statechart` in driving
        only to :attr:`map_goal`, given in the root of the fetched world, which is the
        map frame.
        """
        statechart = Statechart(context=context)
        statechart.add_node(
            node=NavigateAction(
                planar_goal_pose=Pose2Dimensional.from_xy_yaw(
                    x=self.map_goal.x,
                    y=self.map_goal.y,
                    yaw=self.map_goal.yaw,
                    reference_frame=context.world.root,
                )
            )
        )
        return statechart


# %% running it

if __name__ == "__main__":
    main(MapPointDemonstration(executor_type=PumasPlanExecutor))
