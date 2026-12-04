"""
The corner demo on the real HSR, whose base the Pumas navigation of the lab drives.

Start AMCL and Pumas, then Giskard, put the robot in front of a corner, then run it from
this folder::

    source ~/ros_clean_env.sh
    python real_demo.py
"""

from __future__ import annotations

from coraplex.pumas_navigation import PumasPlanExecutor
from demo import CornerNavigationDemonstration, main

# %% running it

if __name__ == "__main__":
    main(CornerNavigationDemonstration(executor_type=PumasPlanExecutor))
