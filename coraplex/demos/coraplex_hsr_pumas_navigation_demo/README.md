# HSR drives around a corner with Pumas

The HSR drives around a corner: first ahead to the corner, then turned towards the side
the corner bends to, further on. The plan is two ordinary `NavigateAction`s, built from
where the robot stands when the plan starts.

| Script | Where it runs | Who drives the base |
|---|---|---|
| `demo.py` | kinematic simulation | Giskard |
| `real_demo.py` | real HSR | the lab's Pumas navigation |

## How Pumas drives

`real_demo.py` runs the plan with the `PumasPlanExecutor` from
`coraplex/src/coraplex/pumas_navigation.py`. Its plan transformation `NavigateWithPumas`
puts a `PumasNavigateAction` to the same pose in the place of every `NavigateAction`. The
`PumasNavigation` node of that action:

1. sends the pose to Pumas on `/move_base_simple/goal` as soon as Pumas listens,
2. succeeds once the base stands within 0.3 m and 0.1 rad of the pose,
3. fails the run if Pumas does not listen, or the base does not arrive, within 3 minutes.

While the node runs, Giskard sends the base no velocity (`ExternalDriveControl` in
giskardpy), so it does not override Pumas. Both drives and everything else of the plan
are one statechart in one Giskard run.

The scene is empty: Pumas knows the walls from its laser map, and Giskard only needs the
robot.

## In simulation

```
python demo.py
```

## On the real robot

Not run so far.

1. Sync the robot clock, start AMCL, set the start pose in RViz and start Pumas
   (`~/start_pumas_live.sh`).
2. In every further terminal, `source ~/ros_clean_env.sh` first, so all processes use the
   robot's RMW, then start Giskard:
   `$PY -m giskardpy.middleware.ros2.scripts.iai_robots.hsr.hsr_velocity`
3. Put the robot in front of a corner, facing it, and set `distance_to_corner`,
   `turning_angle` and `distance_after_corner` of `CornerNavigationDemonstration` to
   that corner.
4. Run `$PY real_demo.py` from this folder.

## Where the numbers come from

| Value | Where | Meaning |
|---|---|---|
| `distance_to_corner = 1.5`, `distance_after_corner = 1.5` | `demo.py` | Placeholders, not measured; set them to the corner the robot stands at. |
| `turning_angle = pi / 2` | `demo.py` | A right-angled corner bending left; negative bends right. |
| `position_threshold = 0.3`, `orientation_threshold = 0.1`, `timeout = 3 min` | `coraplex/src/coraplex/pumas_navigation.py` | Taken over from the earlier `PumasNavigation`; not measured. |
