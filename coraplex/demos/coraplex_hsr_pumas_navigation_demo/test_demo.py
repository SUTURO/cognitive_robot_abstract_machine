#!/usr/bin/env python
"""
The check CI runs on the corner demo.
"""

from __future__ import annotations

import traceback


def main() -> None:
    """
    Run the corner demo in kinematic simulation, where Giskard drives the base, and exit
    non-zero with a traceback on failure or if the base does not end past the corner.
    """
    try:
        import numpy as np

        import demo
        from coraplex.plans.executors import KinematicallySimulatedPlanExecutor
        from coraplex.robot_plans.actions.core.navigation import DrivesBase
        from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix
        from semantic_digital_twin.robots.hsrb import HSRB

        demonstration = demo.CornerNavigationDemonstration(
            executor_type=KinematicallySimulatedPlanExecutor
        )
        start_T_goal = HomogeneousTransformationMatrix.from_xyz_rpy(
            x=demonstration.distance_to_corner, yaw=demonstration.turning_angle
        ) @ HomogeneousTransformationMatrix.from_xyz_rpy(
            x=demonstration.distance_after_corner
        )
        world = demonstration.run()
        base_pose = world.get_semantic_annotations_by_type(HSRB)[0].root.global_pose
        distance = np.hypot(
            float(base_pose.x) - float(start_T_goal.x),
            float(base_pose.y) - float(start_T_goal.y),
        )
        if distance > DrivesBase.threshold:
            raise AssertionError(
                f"The base ended {distance:.3f} m away from the pose past the corner"
            )
    except Exception:
        traceback.print_exc()
        exit(1)


if __name__ == "__main__":
    main()
