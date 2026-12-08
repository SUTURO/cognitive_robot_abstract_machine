# HSR drives around the kitchen island with Pumas

The HSR drives around the west end of the kitchen island of the kitchen lab: from the
south side of the island to its south-west corner, then along its west end to its north
side, where it faces east along the island. The plan is two ordinary `NavigateAction`s.

| Script | Where it runs | Who drives the base |
|---|---|---|
| `demo.py` | kinematic simulation of `KitchenEnvironment` | Giskard |
| `real_demo.py` | real HSR on the laser map `apartment_master1`, without the kitchen | the lab's Pumas navigation |

## The goals

Both goals are computed from the outline of the `KitchenIsland` in `KitchenEnvironment`,
`island_clearance = 0.8 m` away from it:

| Goal | In the kitchen | In `apartment_master1` | Facing |
|---|---|---|---|
| South-west corner | (1.50, -0.74) | (1.89, -0.69) | north |
| North of the island | (1.50, 1.67) | (2.03, 1.72) | east, along the island |

The island spans x 2.30 to 4.75 and y 0.06 to 0.87 in the kitchen. The kitchen lies in
`apartment_master1` at `map_T_scene = (0.44, 0.14, yaw -0.058)`, the fit of the kitchen to
sofa demo (`coraplex_hsr_kitchen_to_sofa_demo`).

## How Pumas drives

`real_demo.py` runs the plan with the `PumasPlanExecutor` from
`coraplex/src/coraplex/pumas_navigation.py`. Its plan transformation `NavigateWithPumas`
puts a `PumasNavigateAction` to the same pose in the place of every `NavigateAction`. That
action drives to the position first and turns afterwards, because Pumas turns the base to
the goal orientation while it is still driving, which drives the base sideways or
backwards for a moment. Its first step, the `PumasNavigation` node:

1. sends Pumas the position of the pose on `/move_base_simple/goal` as soon as Pumas
   listens, facing from where the base stands towards that position, so Pumas has no turn
   left to make when it arrives,
2. succeeds once the base stands within 0.3 m of the position, however it is turned,
3. fails the run if Pumas does not listen, or the base does not arrive, within 3 minutes.
4. stops Pumas on `/navigation/stop` once it ends, or once the run is canceled, so the
   base does not drive on when the demo or its Giskard goal is stopped.

While the node runs, Giskard sends the base no velocity (`ExternalDriveControl` in
giskardpy), so it does not override Pumas. Then Giskard turns the base on the spot to the
orientation of the pose (`CartesianOrientation`, within 0.01 rad). Pumas and the turn are
one statechart in one Giskard run.

## In simulation

```
python demo.py
```

The robot starts at `robot_start = (2.3, -1.0)`, facing north, as in the kitchen to sofa
demo. `test_demo.py` runs this in CI and checks that the base ends at the goal north of
the island.

## On the real robot

`real_demo.py` does not drive around the island: the kitchen does not lie correctly on the
laser map yet, so it is not merged into the world, and the robot drives to the single
goal `map_goal = (4.24, -0.858)` in the map frame of `apartment_master1`, facing north.
Pumas avoids obstacles on its own laser map.

1. Sync the robot clock, stop the TMC localization, start AMCL on `apartment_master1`,
   set the start pose in RViz and start Pumas (`~/start_pumas_live.sh`).
2. In every further terminal, `source ~/ros_clean_env.sh` first, so all processes use the
   robot's RMW, then start Giskard:
   `$PY -m giskardpy.middleware.ros2.scripts.iai_robots.hsr.hsr_velocity`. Start it
   fresh, so it holds no kitchen from an earlier run.
3. Run `$PY real_demo.py` from this folder.

## Where the numbers come from

| Value | Where | Meaning |
|---|---|---|
| `island_clearance = 0.8` | `demo.py` | More than the 0.6 m the safety limiter of the HSR stops at; the extra 0.2 m is a margin, not measured. |
| `robot_start = (2.3, -1.0)`, facing north | `demo.py` | Taken over from the kitchen to sofa demo: between the counter and the kitchen island. |
| `map_T_scene = (0.44, 0.14, yaw -0.058)` | `demo.py` | Taken over from the kitchen to sofa demo, fitted to three room corners of the laser map. |
| `position_threshold = 0.3`, `timeout = 3 min` | `coraplex/src/coraplex/pumas_navigation.py` | Taken over from the earlier `PumasNavigation`; not measured. |
| 0.01 rad for the turn on the spot | `CartesianOrientation` in giskardpy | The default threshold of Giskard's tasks, as for the `NavigateAction` it replaces; not measured on the robot. |
