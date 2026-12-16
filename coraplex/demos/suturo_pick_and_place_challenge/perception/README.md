# Perception demos

The RoboKudo pipeline and the YOLO weights are in [`robokudo_pipeline/`](robokudo_pipeline/README.md), which every demo
of the challenge shares, milestone 1 included.

## Before you start

Do this in *every* terminal. Python finds the package `perception` only in `suturo_pick_and_place_challenge`, so run
every command from there, not from `perception/` or `perception/robot/`:

```bash
cd ~/libs/cram-suturo/cognitive_robot_abstract_machine/coraplex/demos/suturo_pick_and_place_challenge
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash        # the HSR workspace, with iai_objects
export PYTHONPATH=$(echo "$PYTHONPATH" | tr ':' '\n' | grep -v -E "robokudo_ws/build/robokudo/src|robokudo_ws/install/robokudo/" | paste -sd:)
```

The last line drops the older RoboKudo of `~/robokudo_ws`, which `~/ros2_ws` sources and which lacks
`robokudo.scripts`. Source ROS before it, since sourcing a workspace puts that RoboKudo back.

Then check, once, that Python uses the packages of *this* repository. If the virtual environment was installed from
another checkout, the demos run that checkout's `coraplex` and `semantic_digital_twin`, such as an older kitchen:

```bash
python -c "import coraplex, semantic_digital_twin, robokudo; print(coraplex.__file__, semantic_digital_twin.__file__, robokudo.__file__)"
```

Every path must lie in this repository. If not, put its packages first:

```bash
export PYTHONPATH=$(ls -d $(git rev-parse --show-toplevel)/*/src | paste -sd:):$PYTHONPATH
```

`iai_objects` has to be built after every new mesh, such as the dishwasher tab's, or RoboKudo does not find it:

```bash
cd ~/ros2_ws && colcon build --packages-select iai_objects --merge-install
```

| Error | Cause |
|---|---|
| `No module named 'builtin_interfaces'` (or `rclpy`) | ROS is not sourced in this terminal. |
| `No module named 'perception'` | The command runs in another folder than `suturo_pick_and_place_challenge`. |
| `No module named 'robokudo.scripts'` | The older RoboKudo of `~/robokudo_ws` is still on the `PYTHONPATH`. |

### From PyCharm

Run a demo as a module, not as a file: a file run from PyCharm does not find `perception`, whatever is marked as
sources root. In the run configuration:

- *Module*, not *Script*: `perception.robot.shelf_choice_demo` (or `perception.robot.table_demo`,
  `perception.simulation.shelf_choice_rviz_demo`)
- *Working directory*: `coraplex/demos/suturo_pick_and_place_challenge`
- *Environment variables*: a `PYTHONPATH` without `robokudo_ws/build/robokudo/src` and `robokudo_ws/install/robokudo/`,
  otherwise the older RoboKudo fails with `No module named 'robokudo.annotators.foundation_pose'`

On the SUTURO laptop these run configurations exist as `shelf_choice_demo (perception)`, `table_demo (perception)` and
`shelf_choice_rviz_demo (perception)`.

## `robot/` – on the real HSR

Giskard (`hsr_velocity.py`) is started from PyCharm.

1. Start RoboKudo. Both demos use the same pipeline (YOLO + FoundationPose):

   ```bash
   python -m robokudo.scripts.main _ae shelf_objects _ros_pkg perception.robokudo_pipeline
   ```

2. Start the demo:

| Demo | Command | What the robot does |
|---|---|---|
| Table | `python -m perception.robot.table_demo` | Looks at the table in front of it, says what stands on it from left to right and logs each object's position. |
| Shelf choice | `python -m perception.robot.shelf_choice_demo` | Stands before the shelf, looks at its shelf layers from the top down (shelf 1 at the top), says what stands on each and where, then says where it would put the Fanta and the mayonnaise. |

Add `_no3d` to the RoboKudo command if the Open3D viewer crashes. The pipeline needs the ROS package `iai_objects`.

Both demos put every object FoundationPose poses (the textured objects of `iai_objects`) into the world model with its
mesh, so it shows in RViz on `/semworld/viz_marker` where it stands in the map; seen again, it is moved. It stands
upright with the bottom of its mesh on the surface it was seen on, and once the robot no longer sees it on the surface it
looks at, it is removed. Once a plan picks it up it moves with the hand, and once placed it stays where it was put. Other
objects are only said, since their size is unknown. The objects carry the categories of `semantic_digital_twin`, so
Giskard (`hsr_velocity.py`) starts as usual.

Tests: `python -m pytest perception/robot/tests`.

## `simulation/` – kinematic simulation in RViz2

Set up the terminal as in [Before you start](#before-you-start); neither Giskard nor RoboKudo is needed.

| Demo | Command | What the robot does |
|---|---|---|
| Shelf choice RViz | `python -m perception.simulation.shelf_choice_rviz_demo` | Drives before the cupboard, looks at its shelf layers from the top down and logs what stands on each, then takes the milk off the dining table and puts it onto the shelf layer that fits it best, logging why. |

Follow it in RViz2 on `/semworld/viz_marker`; what the robot would say is logged in the terminal. The objects come from the
world model, not from a camera.

Tests: `python -m pytest perception/simulation/tests`.

## Shared code

Every demo of the challenge, milestone 1 included, can import these:

- `shelf_ontology.py`: the categories of the RoboCup@Home rulebook, the class in the ontology of every class the YOLO
  model detects, and the choice of the shelf layer.
- `surfaces.py`: where an object stands on a surface (left, middle, right), the sentences about it, and the shelf layers
  of the cupboard.
- `seen_objects.py`: the objects RoboKudo answers with, with their pose relative to the robot.
