# Perception demos

The YOLO weights `ultimate_model_v26_1.26.5.pt` are in `models/`.

## `robot/` – on the real HSR

Source ROS 2 and the HSR workspace, start Giskard, then start RoboKudo and the demo from `robot/`. Both demos use
the same RoboKudo pipeline (YOLO + FoundationPose):

```bash
python -m robokudo.scripts.main _ae shelf_objects _ros_pkg perception_m1_robokudo
```

On the robot's laptop the sourced `robokudo_ws` puts an older RoboKudo without `robokudo.scripts` on the
`PYTHONPATH`, so the command fails with `No module named 'robokudo.scripts'`. Drop it from the `PYTHONPATH` first:

```bash
export PYTHONPATH=$(echo "$PYTHONPATH" | tr ':' '\n' | grep -v -E "robokudo_ws/build/robokudo/src|robokudo_ws/install/robokudo/" | paste -sd:)
python -m robokudo.scripts.main _ae shelf_objects _ros_pkg perception_m1_robokudo
```

| Demo | Command | What the robot does |
|---|---|---|
| Table | `python table_demo.py` | Looks at the table in front of it, says what stands on it from left to right and logs each object's position. |
| Shelf choice | `python shelf_choice_demo.py` | Stands before the shelf, looks at its shelf layers from the top down (shelf 1 at the top), says what stands on each and where, then says where it would put the Fanta and the mayonnaise. |

Add `_no3d` to the RoboKudo command if the Open3D viewer crashes. The pipeline needs the ROS package `iai_objects`.

Both demos put every object FoundationPose poses (the textured objects of `iai_objects`) into the world model with its
mesh, so it shows in RViz on `/semworld/viz_marker` where it stands in the map; seen again, it is moved. It stands
upright with the bottom of its mesh on the surface it was seen on, and once the robot no longer sees it on the surface it
looks at, it is removed. Once a plan picks it up it moves with the hand, and once placed it stays where it was put. Other
objects are only said, since their size is unknown. The objects carry the categories of `semantic_digital_twin`, so
Giskard (`hsr_velocity.py`) starts as usual.

Tests: `python -m pytest tests` in `robot/`.

## `simulation/` – kinematic simulation in RViz2

Start it from the `suturo_pick_and_place_challenge` folder, with ROS 2 and the ROS workspace sourced, so it can build on the base demo there.

| Demo | Command | What the robot does |
|---|---|---|
| Shelf choice RViz | `python -m perception.simulation.shelf_choice_rviz_demo` | Drives before the cupboard, looks at its shelf layers from the top down and logs what stands on each, then takes the milk off the dining table and puts it onto the shelf layer that fits it best, logging why. |

Follow it in RViz2 on `/semworld/viz_marker`; what the robot would say is logged in the terminal. The objects come from the
world model, not from a camera.

Tests: `python -m pytest perception/simulation/tests` in `suturo_pick_and_place_challenge/`.

## Shared code

- `robot/shelf_ontology.py`: the categories the shelf demos add to the ontology and the choice of the shelf layer.
- `robot/surfaces.py`: the shelf layers of the cupboard, how the robot looks at them, and the sentences about what stands
  on them.
