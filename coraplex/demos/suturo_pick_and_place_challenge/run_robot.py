"""
Runs the pick-and-place demonstration of milestone 1 on the real HSR, which says its
sentences out loud and drives its base with Pumas. Start Giskard and Pumas and source
the robot's ROS workspace first::

    python run_robot.py
"""

from __future__ import annotations

from coraplex.pumas_navigation import PumasPlanExecutor

from m1.demonstration import main

if __name__ == "__main__":
    main(executor_type=PumasPlanExecutor)
