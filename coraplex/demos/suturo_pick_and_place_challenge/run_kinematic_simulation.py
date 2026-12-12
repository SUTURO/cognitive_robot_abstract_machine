"""
Runs the pick-and-place demonstration of milestone 1 without physics, much faster than
:mod:`run_simulation`, shown in RViz, the robot's sentences said on this computer's
speaker unless ``--silent`` is given::

    python run_kinematic_simulation.py
"""

from __future__ import annotations

from coraplex.plans.executors import KinematicallySimulatedPlanExecutor

from m1.demonstration import main

if __name__ == "__main__":
    main(executor_type=KinematicallySimulatedPlanExecutor)
