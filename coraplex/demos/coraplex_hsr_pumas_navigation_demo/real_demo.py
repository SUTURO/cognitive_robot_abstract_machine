"""
The island corner demo on the real HSR, whose base the Pumas navigation of the lab
drives on the laser map ``apartment_master1``.

Start AMCL and Pumas on ``apartment_master1``, then Giskard, put the robot south of the
kitchen island, between the counter and the island, then run it from this folder::

    source ~/ros_clean_env.sh
    python real_demo.py
"""

from __future__ import annotations

from coraplex.pumas_navigation import PumasPlanExecutor
from demo import IslandCornerDemonstration, main

# %% running it

if __name__ == "__main__":
    main(IslandCornerDemonstration(executor_type=PumasPlanExecutor))
