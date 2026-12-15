# RoboKudo pipeline

The RoboKudo pipeline every demo of the challenge perceives with: YOLO finds the objects in the head camera image,
FoundationPose estimates the 6D pose of the textured objects of `iai_objects`, and every other object gets the pose of the
box around its points.

| File | What it holds |
|---|---|
| `descriptors/analysis_engines/shelf_objects.py` | The pipeline, which RoboKudo loads as `shelf_objects`. |
| `textured_objects.py` | The objects with a textured mesh in `iai_objects`, which FoundationPose poses. |
| `yolo_weights.py` | The YOLO weights in `models/`. |

Start RoboKudo from the `suturo_pick_and_place_challenge` folder, with ROS 2 and the HSR workspace sourced:

```bash
python -m robokudo.scripts.main _ae shelf_objects _ros_pkg perception.robokudo_pipeline
```

A demo asks it what it sees through `RoboKudoQuerying` of `coraplex.perception`, and runs from the same folder, so that
`perception` can be imported.

To detect a new textured object, add the class the YOLO model detects it as to `TexturedObject`; if its directory in
`iai_objects` is named otherwise, return that name from `TexturedObject.mesh_directory_name`.
