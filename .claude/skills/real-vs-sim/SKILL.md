---
name: real-vs-sim
description: Compare a real robot run from a ROS 2 bag with a simulation of the same scene - recreate the scene, let the simulated HSR follow the recorded motion or run the demo itself, line both up on the robot's clock, then compare goals first (object placed, shirt folded) and details after (joints, base, hand and object poses, delays). Use whenever the developer has a bag and asks how real and simulation differ, whether the simulation is realistic, why something works in simulation but not on the HSR, wants to replay a bag in MuJoCo, tune friction, servos or cloth to reality, or asks what to record for such a comparison. For tests in simulation alone use simulation-tests.
allowed-tools: Bash, Read, Write, Edit, Grep, Glob
---

# Compare a real run with its simulation

The question decides the mode, so settle it first:

| Mode | Question | How |
|---|---|---|
| **Follow** | Do robot model and physics behave like the real ones? | The simulated robot is driven along the recorded motion. What it touches is up to the physics. |
| **Rerun** | Does our program do the same in simulation as on the robot? | The demo itself runs in simulation, from the same starting scene. |

Following can't show that the program works, since the robot is handed the answer. A rerun can't separate physics from decisions. If a rerun differs, follow the same bag next: if that differs too, it is the physics or the scene; if not, it is perception or the program.

The commands below run in `.claude/skills/real-vs-sim/scripts`, with the project's Python environment and ROS active. The robot is the HSR; for another one, change the frames and the hand joint in the options of `read_bag.py`, and the robot in `follow_recording.py`. Work in the scratchpad; bags are only read.

## 1. Look at the bag

```bash
python read_bag.py BAG                 # what is in it, and what that rules out
python read_bag.py BAG real.npz        # joints, base, hand and camera as a track
```

Tell the user early what the bag can't answer. Without recorded commands, tracking error and intention can't be told apart. Without depth, nobody knows where objects were. It must be a ROS 2 bag; for a ROS 1 bag, ask before converting.

Look at the pictures too, at least the first, the last and one per event. The bag doesn't say what the task was, and the numbers don't show a dropped object.

## 2. Recreate the scene

- **Furniture:** an existing world first (`iai_maps`, worlds in the demos). Otherwise boxes, measured from the bag's depth pictures or by the user.
- **Objects:** run RoboKudo on the bag, average several pictures while robot and object stand still, and keep the spread: that is `real_known_to` in step 4. Never set an object where the simulation needs it to be.
- **Same frame:** the base pose from the bag is in `map`. Put the furniture into that frame. If the scene comes from another map, match them by furniture seen in both, and say how well that fits.
- **Unknown values** (mass, friction, stiffness): take measured or documented ones, and list every guess. If one is tuned to this bag, the result only counts on another bag.

Put it into a file with `build_scene() -> World`, without the robot. Before going on, compare what the head camera saw with the simulated camera at the same moment, as pictures and as depth. This is the only check against something really *measured*; a scene that is 3 cm off here makes every later number meaningless.

## 3. Run the simulation on the robot's clock

```bash
python follow_recording.py real.npz sim.npz --scene scene.py --objects milk
python run_demo_in_simulation.py sim.npz DEMO.py --call main --options '{"headless": true}' --objects milk
```

The simulation isn't played beside the bag in real time. For every recorded moment it is stepped until its own clock shows the same time, however long the computing takes, so slow cloth doesn't matter. Time stamps come from the message headers.

Things to know when following:
- The recorded **position** of a closed hand isn't its command: the real hand squeezes, a hand told to stand exactly there doesn't. Judge grips by a rerun, or raise the target and say so.
- The base is pulled back onto the recorded path, so that the hand arrives at the object. Its small error is therefore no finding; `--base-gain 0` shows the drift.
- Joints that go beyond the robot model's limits are clamped and reported. That is a real difference between model and robot.
- A demo that steps its physics without `MujocoSim.step_simulation` isn't recorded; call `TrackRecorder` from its loop.

## 4. Compare: goals first

Write down the goals before looking at the numbers, with the limits the user cares about:

```json
[{"name": "milk on the table, m", "real": [0.81, 0.02, 0.74], "sim": [0.83, 0.02, 0.74], "within": 0.03, "real_known_to": 0.01},
 {"name": "milk still upright", "real": true, "sim": true}]
```

```bash
python compare_tracks.py real.npz sim.npz OUT --goals goals.json                  # after following
python compare_tracks.py real.npz sim.npz OUT --goals goals.json --align motion   # after a rerun
```

Then read from coarse to fine, and stop at the first level that differs, because everything after it is a consequence:

1. **Goals:** same result? "Can't tell" is an answer: the real value was measured too coarsely.
2. **Events:** same order, nothing missing, similar durations?
3. **First difference:** which quantity is marked *first*? That is where to look, not at the largest one.
4. **Details:** kind of difference, not just size:

| Pattern | Likely cause |
|---|---|
| constant offset from the start | scene or calibration |
| offset that starts at contact | grasp, friction, squeezing force |
| grows steadily | slipping, drift |
| only while moving, a constant delay | servo gains, delays in control |
| jumps in the base | localization correcting itself |

Always look at `compared.png` and at pictures of both runs at the same event.

`--align motion` matches the runs where the robot is at the same point of its motion. That hides differences in timing on purpose; they are in the events' table. In fast movements it is only good to about 1 cm and 2 degrees.

## 5. Don't claim more than the bag shows

- **Hand and camera poses from tf are computed, not measured**, from joint angles and the same robot model the simulation uses. They agree to a fraction of a millimetre even if the real arm sags by a centimetre. Only camera, depth and force readings show where things really were.
- **One bag is one sample.** Differences are only meaningful if they are larger than those between two real runs of the same task. If there are several bags, compare those with each other first.
- **Tell a cause from a guess.** Change the suspected cause in the simulation and see whether the difference disappears. A 4 s delay of the fingers once looked like bad springs, and was only a target outside the model's joint limits.
- An unchanged simulation compared with itself has to give zero. If in doubt about a script, test it with an offset you put in yourself.

## 6. Report

1. Goals table, and in one sentence whether the simulation can be trusted for this task.
2. First difference: what, when, likely cause, and how that was tested.
3. Table of details, only the lines that matter, with the picture.
4. What was guessed in the scene, and what this bag can't show.
5. What to change, in the simulation or on the robot.

Keep `real.npz`, `sim.npz`, the scene and the goals together in a folder the user is told about.

## Recording a bag for this

If the bag is still to be recorded, ask for: joint states, `/tf`, `/tf_static`, head camera (colour, depth, camera info), hand camera, wrist force, `/map`, and the **commands** (trajectory goals and base velocity; look them up with `ros2 topic list -t` on the robot, don't guess the names). Stand still for 3 s before and after with all objects in view, record the task at least three times, and measure one object's position by hand.
