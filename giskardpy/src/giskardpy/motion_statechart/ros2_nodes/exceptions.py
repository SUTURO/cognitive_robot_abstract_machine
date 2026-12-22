"""
The exceptions the ROS 2 nodes of the motion statechart raise.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import timedelta

from krrood.exceptions import DataclassException
from krrood_spatial_math.spatial_types import Point3Dimensional

# %% driving with Pumas


@dataclass(kw_only=True)
class NavigationGoalNotHeard(DataclassException):
    """
    Nothing listens for navigation goals, so the Pumas navigation is not running.
    """

    topic: str
    """
    The topic the goal would have been published on.
    """

    def error_message(self) -> str:
        return f"Nothing subscribes to {self.topic}."

    def suggest_correction(self) -> str:
        return (
            "Start the Pumas navigation (~/start_pumas_live.sh) and run the demo in the "
            "environment of ~/ros_clean_env.sh, so both use the same RMW."
        )


@dataclass(kw_only=True)
class NavigationTimedOut(DataclassException):
    """
    The base did not reach the goal it was sent to in time.
    """

    goal_position: Point3Dimensional
    """
    Where the base was sent to, in the map frame.
    """

    timeout: timedelta
    """
    How long the base was given.
    """

    def error_message(self) -> str:
        return (
            f"The base did not reach ({float(self.goal_position.x):.2f}, "
            f"{float(self.goal_position.y):.2f}) within "
            f"{self.timeout.total_seconds()} s."
        )

    def suggest_correction(self) -> str:
        return (
            "Check that the path is free (the safety limiter stops for anything closer "
            "than 0.6 m), that AMCL is localized and that the robot clock is synced."
        )
