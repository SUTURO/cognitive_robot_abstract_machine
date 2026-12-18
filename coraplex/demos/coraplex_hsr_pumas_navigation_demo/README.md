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
pose in the place of every `NavigateAction`. That action puts the base at the pose in
three steps:

1. **Pumas drives to the position.** The `PumasNavigation` node:
   - sends Pumas the position of the pose as a goal of its action `/pumas_nav`
     (`pumas_interfaces/action/PumasNav`) as soon as Pumas listens, facing from where the
     base stands towards that position,
   - switches off Pumas' parameter `yaw_correction_omni_behavior` (see below),
   - succeeds once Pumas reports the outcome `OUTCOME_GOAL_REACHED`; any other outcome
     fails the run, also those Pumas counts as a success, such as `OUTCOME_GOAL_RELAXED`,
     which stops up to 1.5 m short of the goal,
   - succeeds without sending a goal if the base already stands within 0.03 m of the
     position,
   - fails the run if Pumas does not listen, rejects the goal, or does not report within 3
     minutes,
   - cancels the goal once it ends before Pumas reported, or once the run is canceled, so
     the base does not drive on without the plan.

   While it runs, Giskard sends the base no velocity (`ExternalDriveControl` in
   giskardpy), so it does not override Pumas.
2. **The action waits until the base stands still** (`DriveStandstill`), in case it still
   rolls after Pumas reported.
3. **Giskard turns the base on the spot** to the orientation of the pose, within the
   threshold of the `NavigateAction` (`TurnInPlaceBaseGoal`). The translation of the base
   is locked while it turns (`BaseTranslationLock`), so it does not drive.

All steps are one statechart in one Giskard run. How close the base stands to the position
is up to Pumas: `simple_move` arrives within its `fine_dist_tolerance`, 0.03 m by default.

With `yaw_correction_omni_behavior` on, which is the default of `navigation.launch.xml` of
`pumas_nav2`, Pumas turns the base to the goal orientation while it drives the last stretch,
sideways if need be. The node switches it off on `/simple_move/set_parameters`. It stays off
until Pumas is started again, also for goals sent from RViz.

Importing `coraplex.pumas_navigation` needs `pumas_interfaces`. The robot has it with Pumas;
elsewhere build it from `pumas_nav2` into a ROS workspace, as the CI image does in
`.github/docker/setup_workspace.py`.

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
| `arrival_tolerance = 0.03` | `PumasNavigation` | The default `fine_dist_tolerance` of `simple_move` in `pumas_nav2`; the lab's launch may set another. |
| `timeout = 3 min` | `PumasNavigation` | Not measured. |
| 0.01 rad at the goal orientation | `threshold` of `NavigateAction` | The default threshold of Giskard's tasks; not measured on the robot. |
| stands still: at most 5 mm and 0.01 rad within 0.3 s | `DriveStandstill` in giskardpy | Not measured. |
| `island_clearance = 0.8` | `demo.py` | More than the 0.6 m the safety limiter of the HSR stops at; the extra 0.2 m is a margin, not measured. |
| `robot_start = (2.3, -1.0)`, facing north | `demo.py` | Between the counter and the kitchen island. |
| `map_T_scene = (0.44, 0.14, yaw -0.058)` | `demo.py` | Where the kitchen lies on the laser map, fitted to three room corners of it. |
