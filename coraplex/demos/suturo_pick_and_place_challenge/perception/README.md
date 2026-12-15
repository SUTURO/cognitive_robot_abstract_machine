# Perception demos

The RoboKudo pipeline and the YOLO weights are in [`robokudo_pipeline/`](robokudo_pipeline/README.md), which every demo
of the challenge shares, milestone 1 included.

## Before you start

Do this in *every* terminal:

```bash
cd <repository>/coraplex/demos/suturo_pick_and_place_challenge
source /opt/ros/jazzy/setup.bash
source ~/ros_ws/install/setup.bash        # the HSR workspace, with iai_objects
```

Then check, once, that Python uses the packages of *this* repository. If the virtual environment was installed from
another checkout, the demos run that checkout's `coraplex` and `semantic_digital_twin`, such as an older kitchen:

```bash
python -c "import coraplex, semantic_digital_twin, robokudo; print(coraplex.__file__, semantic_digital_twin.__file__, robokudo.__file__)"
```

Every path must lie in this repository. If not, put its packages first:

```bash
export PYTHONPATH=$(ls -d <repository>/*/src | paste -sd:):$PYTHONPATH
```

`iai_objects` has to be built after every new mesh, such as the dishwasher tab's, or RoboKudo does not find it:

```bash
cd ~/ros_ws && colcon build --packages-select iai_objects
```

## `robot/` – on the real HSR

1. Start Giskard:

   ```bash
   python -m giskardpy.middleware.ros2.scripts.iai_robots.hsr.hsr_velocity
   ```

2. Start RoboKudo. Both demos use the same pipeline (YOLO + FoundationPose):

   ```bash
   python -m robokudo.scripts.main _ae shelf_objects _ros_pkg perception.robokudo_pipeline
   ```

   On the robot's laptop the sourced `robokudo_ws` puts an older RoboKudo without `robokudo.scripts` on the
   `PYTHONPATH`, so the command fails with `No module named 'robokudo.scripts'`. Drop it from the `PYTHONPATH` first:

   ```bash
   export PYTHONPATH=$(echo "$PYTHONPATH" | tr ':' '\n' | grep -v -E "robokudo_ws/build/robokudo/src|robokudo_ws/install/robokudo/" | paste -sd:)
   ```

3. Start the demo:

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
