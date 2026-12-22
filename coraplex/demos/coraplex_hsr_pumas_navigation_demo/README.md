# HSR navigation with Pumas

The HSR navigates with `PumasNavigateAction`, which has the lab's Pumas navigation drive
the base. The plan of this demo is made of ordinary `NavigateAction`s, which
`PumasPlanExecutor` has Pumas drive.

| Script | Where it runs | Who drives the base |
|---|---|---|
| `demo.py` | kinematic simulation of `KitchenEnvironment` | Giskard |
| `real_demo.py` | real HSR on the laser map `apartment_master1` | the lab's Pumas navigation |

## The navigation action

`PumasPlanExecutor` (`coraplex/src/coraplex/pumas_navigation.py`) runs plans on the real
robot. Its plan transformation `NavigateWithPumas` puts a `PumasNavigateAction` to the same
pose in the place of every `NavigateAction`. That action puts the base at the pose in two
steps:

1. **Pumas drives to the position.** The `PumasNavigation` node:
   - sends Pumas the position of the pose on `/move_base_simple/goal` as soon as Pumas
     listens, facing from where the base stands towards that position,
   - succeeds once the base stands within 0.3 m of the position, however it is turned,
   - fails the run if Pumas does not listen, or the base does not arrive, within 3
     minutes,
   - stops Pumas on `/navigation/stop` once it ends, or once the run is canceled, so the
     base does not drive on without the plan.

   While it runs, Giskard sends the base no velocity (`ExternalDriveControl` in
   giskardpy), so it does not override Pumas.
2. **Giskard turns the base on the spot** to the orientation of the pose
   (`CartesianOrientation`, within 0.01 rad).

Pumas turns the base to the goal orientation while it is still driving, which drives the
base sideways or backwards just before the goal. The action therefore leaves the turn to
Giskard once the base stands at the position. Both steps are one statechart in one
Giskard run.

## On the real robot

`real_demo.py` drives the HSR to the single goal `map_goal = (4.24, -0.858)` in the map
frame of `apartment_master1`, facing north. Pumas avoids the obstacles on its own laser
map.

1. Sync the robot clock, stop the TMC localization, start AMCL on `apartment_master1`,
   set the start pose in RViz and start Pumas (`~/start_pumas_live.sh`).
2. In every further terminal, `source ~/ros_clean_env.sh` first, so all processes use the
   robot's RMW, then start Giskard:
   `$PY -m giskardpy.middleware.ros2.scripts.iai_robots.hsr.hsr_velocity`. Start it
   fresh, so it holds no kitchen from an earlier run.
3. Run `$PY real_demo.py` from this folder.

## In simulation

```
python demo.py
```

Giskard drives the HSR around the west end of the kitchen island in `KitchenEnvironment`:
from `robot_start = (2.3, -1.0)` south of the island to its south-west corner, then to its
north side, where it faces east along the island. Both goals lie `island_clearance = 0.8 m`
away from the island. `test_demo.py` runs this in CI and checks that the base ends at the
goal north of the island.

## Where the numbers come from

| Value | Where | Meaning |
|---|---|---|
| `position_threshold = 0.3`, `timeout = 3 min` | `giskardpy/src/giskardpy/motion_statechart/ros2_nodes/pumas_navigation.py` | Not measured. |
| 0.01 rad for the turn on the spot | `CartesianOrientation` in giskardpy | The default threshold of Giskard's tasks, as for the `NavigateAction` it replaces; not measured on the robot. |
| `island_clearance = 0.8` | `demo.py` | More than the 0.6 m the safety limiter of the HSR stops at; the extra 0.2 m is a margin, not measured. |
| `robot_start = (2.3, -1.0)`, facing north | `demo.py` | Between the counter and the kitchen island. |
| `map_T_scene = (0.44, 0.14, yaw -0.058)` | `demo.py` | Where the kitchen lies on the laser map, fitted to three room corners of it. |
