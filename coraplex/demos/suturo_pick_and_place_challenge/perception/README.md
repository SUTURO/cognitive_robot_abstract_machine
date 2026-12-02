# Perception demos

The YOLO weights `ultimate_model_v8_1.26.2.pt` are git-ignored; copy them into `models/` by hand.

## `robot/` – on the real HSR

Source ROS 2 and the HSR workspace, start Giskard, then start RoboKudo and the demo from `robot/`.

| Demo | RoboKudo | Demo | What the robot does |
|---|---|---|---|
| YOLO | `python -m robokudo.scripts.main _ae say_what_is_seen _ros_pkg perception_m1_robokudo` | `python perception_m1_demo.py` | Looks ahead and says what it sees. |
| YOLO + FoundationPose | `python -m robokudo.scripts.main _ae pose_what_is_seen _ros_pkg perception_m1_robokudo` | `python perception_pose_demo.py` | Says what it sees and where (left, middle, right) and logs each object's position. |
| Shelf choice | `python -m robokudo.scripts.main _ae shelf_objects _ros_pkg perception_m1_robokudo` | `python shelf_choice_demo.py` | Stands before the shelf, looks at its shelf layers from the top down, says what stands on each and where, then says where it would put the muesli. |

Add `_no3d` to the RoboKudo command if the Open3D viewer crashes. The FoundationPose pipeline needs the ROS package `iai_objects`.

Tests: `python -m pytest tests` in `robot/`.

## `simulation/` – kinematic simulation in RViz2

Start it from the `suturo_pick_and_place_challenge` folder, with ROS 2 and the ROS workspace sourced, so it can build on the base demo there.

| Demo | Command | What the robot does |
|---|---|---|
| Shelf ontology | `python -m perception.simulation.shelf_ontology_demo` | Takes the milk off the dining table and puts it onto the cupboard's shelf layer that fits it best. |

Follow it in RViz2 on `/semworld/viz_marker`.

Tests: `python -m pytest perception/simulation/tests` in `suturo_pick_and_place_challenge/`.

## Shared code

`robot/shelf_ontology.py` holds the categories both shelf demos add to the ontology and the choice of the shelf layer.
