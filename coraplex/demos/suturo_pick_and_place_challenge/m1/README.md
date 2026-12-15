# Milestone 1 demo

The HSR starts in the door and tidies up the kitchen:

1. Fanta from the dining table onto the shelf, next to the cola
2. Soup from the dining table onto an empty shelf layer
3. Chips from the dining table into the trash can
4. Cereal from the small table (`coffee_table`) onto the dining table
5. Milk from the small table onto the dining table, next to the cereal
6. Asks for the dishwasher to be opened, waits 10 seconds and picks up the dishwasher tab

> **Note:** picking up and placing are still placeholders. The robot drives, looks and speaks, but only parks its arm
> where it should handle an object, and every object stays where it is.

| Run | Command | What it is for |
|---|---|---|
| Kinematic simulation | `python run_kinematic_simulation.py` | Checking the order of the plan and the drives. No physics, takes a few minutes, shown in RViz. |
| MuJoCo | `python run_simulation.py` | The same with physics. Much slower, around half an hour. Opens its own window. |
| Real robot (Toya) | `python run_robot.py` | [Not ready yet](#on-the-real-robot). |

The three files are in the folder above this one (`suturo_pick_and_place_challenge`). Run every command there, with
ROS 2 sourced and the workspace's virtual environment active. Check that Python uses this repository's packages, as
[`perception/README.md`](../perception/README.md#before-you-start) shows.

## In simulation

> **Warning:** Toya listens on `ROS_DOMAIN_ID=5`. Use another number for simulation, the same one in *every* terminal.

Start RViz in the first terminal:

```bash
export ROS_DOMAIN_ID=87
rviz2 -f world
```

Start the demo in a second terminal:

```bash
cd <repository>/coraplex/demos/suturo_pick_and_place_challenge
export ROS_DOMAIN_ID=87
python run_kinematic_simulation.py
```

### Sound

The robot's sentences are logged in the terminal and said on your computer's speaker; nothing else has to be started.
The robot waits until a sentence is said, as on Toya; add `--silent` to only log the sentences and save that time:

```bash
python run_kinematic_simulation.py --silent
```

The sound needs `spd-say`. Ubuntu Desktop usually has it; Docker, WSL and Ubuntu Server usually do not. Without it, the
demo warns once and only logs the sentences. To install it:

```bash
sudo apt install speech-dispatcher
```

### Setting up RViz

Needed once; save it with Ctrl+S.

1. Add a **MarkerArray** display (*Add* → *By display type*).
2. Set its topic to `/semworld/viz_marker`.
3. Open the topic's settings and set **Durability Policy** to **Transient Local**.
4. Set **Fixed Frame** to `world`.

### RViz stays empty

| Check | How |
|---|---|
| Both terminals use the same `ROS_DOMAIN_ID` | `echo $ROS_DOMAIN_ID` in both. An `export` only holds for its own terminal, and RViz has to be restarted after a change. |
| The demo publishes | `ros2 topic list` in a terminal with the same number shows `/semworld/viz_marker` while the demo runs. |
| RViz is set up | The four settings above. |

If the robot jumps back and forth, two demos are running with the same `ROS_DOMAIN_ID`. Stop one, or give it and its
RViz another number.

### In PyCharm

Right-click `run_kinematic_simulation.py` and choose *Run*, then add `ROS_DOMAIN_ID=87` to the environment variables of
its run configuration. Do not mark `m1` as a sources root: its `perception.py` would hide the `perception` folder.

## On the real robot

> **Warning:** this has never been run on Toya, and the robot does not handle any object yet.

To be done first:

- **The perception has not been tried on Toya.** `CameraPerception` asks RoboKudo, which has to run beforehand, started
  from `suturo_pick_and_place_challenge`: `python -m robokudo.scripts.main _ae shelf_objects _ros_pkg perception.robokudo_pipeline`.
  It moves every object of the challenge it sees to where it stands in the world model, and puts an object onto the shelf
  layer the shelf ontology chooses. In simulation, `WorldModelPerception` reports the objects where `scene.py` puts them.
- **Manipulation is a placeholder** (`ManipulationPlaceholder`), see the note at the top.
- **The place of the kitchen in the robot's map is not set.** `map_T_scene` of `PickAndPlaceDemonstration` is the
  identity. If the kitchen does not line up with the map in RViz, the robot drives to the wrong places.

To run it:

1. Make sure the robot is localized in its map, and put it in the door.
2. In every terminal, source ROS 2 and the robot's workspace, which provides `tmc_voice_msgs`, and check that
   `echo $ROS_DOMAIN_ID` prints `5`.
3. Start Giskard. Start it fresh for every run, so that it holds no kitchen from an earlier one:

   ```bash
   python -m giskardpy.middleware.ros2.scripts.iai_robots.hsr.hsr_velocity
   ```

4. Start RoboKudo, which the robot sees with, from `suturo_pick_and_place_challenge`; see
   [`perception/README.md`](../perception/README.md#before-you-start) for the setup it needs:

   ```bash
   cd <repository>/coraplex/demos/suturo_pick_and_place_challenge
   python -m robokudo.scripts.main _ae shelf_objects _ros_pkg perception.robokudo_pipeline
   ```

5. Start the demo:

   ```bash
   cd <repository>/coraplex/demos/suturo_pick_and_place_challenge
   python run_robot.py
   ```

The robot starts to move right away: it lowers its torso, parks its arm and drives to the dining table. Keep the
emergency stop at hand.

Toya says the sentences with its own speech engine, see [`speech/README.md`](../speech/README.md).

## Adding your part

| Who | What to implement | Where to return it |
|---|---|---|
| Sedef | `Perception` in `perception.py`: which objects stand on a surface and the sentence about them, and which shelf layer suits an object and why | `create_perception` in `demonstration.py` |
| Marc | `Manipulation` in `manipulation.py`: the steps for picking up and placing an object | `create_manipulation` in `demonstration.py` |

The docstrings of the two interfaces say what the plan expects. The order of the plan is in `demonstration.py`, the
places the robot stops at are in `stations.py`, and the kitchen with its objects is in `scene.py`.
