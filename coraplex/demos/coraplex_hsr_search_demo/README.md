# Searching a room for an object

This tutorial shows how to let a robot search a room for an object: it is given the kind of
object and the room, and finds the surfaces of the room, where to stand and where to look
on its own.

## 1. Search a room in your plan

`SearchRoomAction` takes the kind of object and the room, both as they are in the world:

```python
from coraplex.robot_plans.actions.composite.searching import SearchRoomAction
from semantic_digital_twin.reasoning.queries import annotation_class_by_label

search = SearchRoomAction(
    object_type=annotation_class_by_label("milk"),
    room=world.get_semantic_annotation_by_name("kitchen"),
)
```

Put it into the statechart of your plan like any other action. Once it ran,
`search.found_surface` is the surface it saw the object on, or `None`. It fails when it saw
the object on no surface, so wrap it in a `TryInOrder` if the plan is to go on either way.

With `detects_only_in_room=True`, only an object seen in the searched room counts: one seen
through a door in another room is neither taken for it nor moved there. The demo searches
this way. Without it, every detection counts, wherever the object is seen.

Both searches look with the robot's default camera unless they are given another one as
`camera`, such as the Asus Xtion on top of the HSR's head, which RoboKudo sees through:

```python
[xtion] = world.get_semantic_annotations_by_type(HSRBHeadRGBDCamera)
search = SearchRoomAction(object_type=..., room=..., camera=xtion)
```

The world model checks visibility through that camera. When RoboKudo answers the
queries, its camera source must be configured to use the same camera.

To search a single surface, such as a table someone named, use `SearchSurfaceAction`, which
the room search runs for each surface:

```python
from coraplex.robot_plans.actions.composite.searching import SearchSurfaceAction

search = SearchSurfaceAction(
    object_type=annotation_class_by_label("milk"),
    surface=world.get_semantic_annotation_by_name("coffee_table"),
    floors=[world.get_semantic_annotation_by_name("living_room").floor],
)
```

## 2. What the search does

1. **Driving and raising the camera.** Before each drive the robot lowers its torso and looks
   straight ahead, the way it drives (`GetReadyToDriveAction`). Once it stands, it raises the
   torso just far enough for the camera it looks with to be as high as the place it looks at,
   so it looks down onto the top. The Xtion on top of the HSR's head is high enough for every
   top of this kitchen with the torso down; the lower camera between its eyes needs the torso
   halfway up for all but the coffee table.
2. **The surfaces of the room.** A room only knows its floor. The search takes the furniture
   standing over the floor that things stand on openly, such as tables, counter tops and
   sofas, and leaves out closed containers such as drawers. It searches the sofa's seat,
   not its backrest or armrests. The nearest surface comes first.
3. **Where to stand.** For each surface, `CloseVisibilityLocation` samples places from which
   the camera sees the middle of its top, the likelier the closer they are to the distance
   the arm grasps from, so that picking up what it finds needs hardly any driving.
   `NavigableLocation` keeps those where the base stands on the free floor of the room, and
   `ClearViewLocation` those from which no furniture hides a place the robot looks at. A
   place is first tried in a copy of the world, and the first one that works is driven to.
4. **How to get there.** `PathPlanningNavigateAction` drives around the furniture, also from
   another room through the doors.
5. **Looking.** The robot turns its head to a few places along the middle of the top, as many
   as its camera needs to take in every corner of the top from right in front of it: three
   for each surface of this kitchen. It detects the object above the top, and the first
   surface it is detected on ends the search.
6. **Looking again from another direction.** Something on a surface can hide the object from
   where the robot stood. Once every surface was searched in vain, the search goes through
   them again, the last one first, each from a place at least 90 degrees around it from where
   the robot stood the first time. `DifferentDirectionLocation` keeps those places.

## 3. See through RoboKudo

The detections ask the world model unless they are rewritten. To let RoboKudo answer them in
the simulation, add the rewriting to the context and start the object detection of RoboKudo:

```python
from coraplex.plans.plan_transformation import PlanRewriting
from coraplex.robot_plans.plan_transformations import DetectWithRoboKudo
from robokudo.analysis_engine_process import AnalysisEngineModule, AnalysisEngineProcess
from robokudo.io.simulated_camera import RoboKudoSimulatedPerception

extensions.append(PlanRewriting(transformations=[DetectWithRoboKudo()]))
simulated_perception = RoboKudoSimulatedPerception(
    analysis_engine=AnalysisEngineProcess(analysis_engine=AnalysisEngineModule.OBJECT_DETECTION)
)
```

The object detection searches the camera image with OWLv2 for the words of the kind, such as
`salt container` for `SaltContainer`, alone and followed by what it may come in, such as
`salt container box`. It answers with the positions of what it found, in `map`, and only
what lies above the surface counts.

## In this demo

`demo.py` puts a milk carton on the kitchen counter, a box of corn flakes on the desk and a
bowl on the coffee table. The carton and the box are printed, so that RoboKudo can tell
them from other boxes; the bowl it tells by its shape. The HSR starts in the living room.
Run it from this folder after `cramsetup`, which makes ROS importable:

| Run | What happens |
|---|---|
| `python demo.py` | The HSR drives into the kitchen, searches the sideboard, then the counter top, for the milk, prints `Found the milk on: counter_top` and goes to pick the milk up. |
| `python test_demo.py` | The same without a viewer and with the world model seeing, as in CI, picking the milk up. |

For the pick-up, `GetReadyToDriveToPickUp` lowers the torso and looks ahead before the robot
drives to where it reaches the milk. Once the robot stands and faces the milk,
`LiftHandAboveSupportBeforePickUp` raises the torso to the lowest state that holds the parked
hand 0.05 m above the bottom of the milk (`hand_clearance`). Otherwise the hand would start
0.25 m below the top of the counter and scrape its edge, the dishwasher handle below it and
the cabinet front on the way up. The pick-up itself then moves the torso and the arm together
as it needs. The robot stands there 0.1 m further from the furniture than its radius
(`free_floor_clearance` of `MoveAndPickUpAction.from_graspable_by_closest_grasps`), so its arm
reaches over the edge of the counter top instead of getting stuck below it.

While it searches, the robot keeps 0.25 m further from the furniture than its radius, on its
way and where it stands (`search_obstacle_clearance`, given to `SearchRoomAction` as
`obstacle_clearance`).

To search for another object or room, call `main(object_name="cereal", room_name="living room")`:
the HSR searches the desk, the sofa and the coffee table, the nearest first, and finds the corn
flakes on the desk. The search looks with, and RoboKudo sees through, the Asus Xtion on top of
the HSR's head; `main(camera_type=...)` mounts and looks with another camera of the HSR, such as
`HSRBHandCamera`, and the simulation renders color and depth images for each of them.

The room names are `kitchen`, `living room`, `bed room`, and `bathroom`. Underscores
also work in place of spaces. The demo puts the milk in the kitchen, and the cereal and
bowl in the living room.

Without a viewer, on a laptop without a graphics card of its own, `test_demo.py` found the milk
after about 5 minutes and held it after about 7. With RoboKudo seeing, the milk was found after
about 8 minutes and held after about 11: RoboKudo detected the carton as `milk carton` with a
confidence of 0.25, 3 cm from where it stands, just above the 0.2 the detector accepts by
default.
