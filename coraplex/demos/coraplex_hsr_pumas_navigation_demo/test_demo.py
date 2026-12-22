#!/usr/bin/env python
"""
The check CI runs on the island corner demo.
"""

from __future__ import annotations

import traceback


def main() -> None:
    """
    Run the island corner demo in kinematic simulation, where Giskard drives the base,
    and exit non-zero with a traceback on failure or if the base does not end north of
    the island, :attr:`~demo.IslandCornerDemonstration.island_clearance` away from it.
    """
    try:
        import numpy as np

        import demo
        from coraplex.robot_plans.actions.core.navigation import DrivesBase
        from semantic_digital_twin.robots.hsrb import HSRB
        from semantic_digital_twin.semantic_annotations.semantic_annotations import (
            KitchenIsland,
        )

        demonstration = demo.IslandCornerDemonstration(
            executor_type=demo.KinematicallySimulatedPlanExecutor
        )
        world = demonstration.run()
        [island] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=KitchenIsland
        )
        outline = island.bounding_box_collection_in_frame(
            reference_frame=world.root
        ).bounding_box()
        base_pose = world.get_semantic_annotations_by_type(
            semantic_annotation_type=HSRB
        )[0].root.global_pose
        distance = np.hypot(
            float(base_pose.x) - (outline.min_x - demonstration.island_clearance),
            float(base_pose.y) - (outline.max_y + demonstration.island_clearance),
        )
        if distance > DrivesBase.position_threshold:
            raise AssertionError(
                f"The base ended {distance:.3f} m away from the goal north of the island"
            )
    except Exception:
        traceback.print_exc()
        exit(1)


if __name__ == "__main__":
    main()
