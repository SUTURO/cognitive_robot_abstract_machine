# Perception

What the robot sees, shared by every demo of the challenge.

| File | What it holds |
|---|---|
| `robokudo_pipeline/descriptors/analysis_engines/shelf_objects.py` | The RoboKudo pipeline: YOLO finds the objects, FoundationPose poses the textured ones, every other object gets the pose of the box around its points. |
| `robokudo_pipeline/yolo_weights.py` | The YOLO weights in `robokudo_pipeline/models/`. |
| `robokudo_pipeline/textured_objects.py` | The objects with a textured mesh in `iai_objects`, which FoundationPose poses. |
| `shelf_ontology.py` | The categories of the RoboCup@Home rulebook (drinks, food, ...), the category of every YOLO class, and the choice of the shelf layer. |
| `seen_objects.py` | The objects RoboKudo answers with, with their pose relative to the robot. |
| `surfaces.py` | Where an object stands on a surface (left, middle, right) and the sentence about it. |

A demo asks RoboKudo through `RoboKudoQuerying` of `coraplex.perception`; see `m1/robot_perception.py`.

## Before you start

Do this in *every* terminal, and run every command from `suturo_pick_and_place_challenge`, since Python finds
`perception` only there:

```bash
cd <repository>/coraplex/demos/suturo_pick_and_place_challenge
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash        # the HSR workspace, with iai_objects
export PYTHONPATH=$(echo "$PYTHONPATH" | tr ':' '\n' | grep -v -E "robokudo_ws/build/robokudo/src|robokudo_ws/install/robokudo/" | paste -sd:)
```

The last line drops the older RoboKudo of `~/robokudo_ws`, which the HSR workspace puts back; so it comes after sourcing.

Check once that Python uses the packages of *this* repository:

```bash
python -c "import coraplex, semantic_digital_twin, robokudo; print(coraplex.__file__, semantic_digital_twin.__file__, robokudo.__file__)"
```

If a path lies elsewhere, put this repository's packages first:

```bash
export PYTHONPATH=$(ls -d $(git rev-parse --show-toplevel)/*/src | paste -sd:):$PYTHONPATH
```

## Starting RoboKudo

```bash
python -m robokudo.scripts.main _ae shelf_objects _ros_pkg perception.robokudo_pipeline
```

Add `_no3d` if the Open3D viewer crashes.

## Changing the YOLO weights

The SUTURO weights come from the `weights/` folder of
[`robokudo_suturo`](https://gitlab.informatik.uni-bremen.de/suturo/robokudo_suturo).

1. Copy the `.pt` file into `robokudo_pipeline/models/`.
2. Add it to `ModelFile` in `robokudo_pipeline/yolo_weights.py`.
3. Set `pretrained_model` in `shelf_objects.py` to it.
4. Check the classes the model detects:

   ```bash
   python -c "from ultralytics import YOLO; print(sorted(YOLO('perception/robokudo_pipeline/models/<file>.pt').names.values()))"
   ```

   A class whose name begins with none of the prefixes in `DetectedObjectCategory` (`shelf_ontology.py`) gets no
   category, so the robot cannot choose a shelf layer for it: add its prefix there. Every class name
   `ChallengeObjectClassNames` (`m1/robot_perception.py`) or `TexturedObject` uses has to exist in the model exactly so.

Commit only the weights in use: every `.pt` file stays in the git history for good.

## A new object with a textured mesh

Add the class YOLO detects it as to `TexturedObject`; if its directory in `iai_objects` is named otherwise, return that
name from `TexturedObject.mesh_directory_name`. Then build `iai_objects` again:

```bash
cd ~/ros2_ws && colcon build --packages-select iai_objects --merge-install
```

## From PyCharm

Run a demo as a module, not as a file, or it does not find `perception`:

- *Module*, not *Script*, such as `run_robot`
- *Working directory*: `coraplex/demos/suturo_pick_and_place_challenge`
- *Environment variables*: a `PYTHONPATH` without `robokudo_ws/build/robokudo/src` and `robokudo_ws/install/robokudo/`

## Problems

| Error | Solution |
|---|---|
| `No module named 'builtin_interfaces'` (or `rclpy`) | Source ROS in this terminal, as in [Before you start](#before-you-start). |
| `No module named 'perception'` | Run from `suturo_pick_and_place_challenge`, or in PyCharm as a module. |
| `No module named 'robokudo.scripts'` or `'robokudo.annotators.foundation_pose'` | The older RoboKudo of `~/robokudo_ws` is on the `PYTHONPATH`: run the `export PYTHONPATH` line again, after sourcing. |
| RoboKudo does not find a mesh | Build `iai_objects` again, as in [A new object with a textured mesh](#a-new-object-with-a-textured-mesh). |
| An object is never seen | Lower `detection_threshold` in `shelf_objects.py`, and check that the class name in the code is the model's, as in step 4 of [Changing the YOLO weights](#changing-the-yolo-weights). |
| A demo shows another kitchen or an old plan | Python uses another checkout: check the paths as in [Before you start](#before-you-start). |
