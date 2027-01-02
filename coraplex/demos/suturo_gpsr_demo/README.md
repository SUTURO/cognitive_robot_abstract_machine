# SUTURO GPSR: carrying out instructions

An operator tells the HSR what to do, such as "Bring me the milk." The robot asks for three
tasks, turns each into a plan and carries them out together, in as few room visits as possible.

| File | What it holds |
|---|---|
| `demo.py` | `GpsrDemonstration`: the scene, the conversation and what the robot says about itself |
| `real_demo.py` | `RealGpsrDemonstration`: the same on the real HSR, with Pumas and RoboKudo; **not tested on the robot yet** |
| `test_demo.py` | A quick check of a whole run: no sound, no physics, no RoboKudo and stored plans |
| `tests/` | The tests of the demo |

## 1. Set up

From the root of the repository:

```
sudo apt install libportaudio2     # the microphone
uv sync --extra speech --extra dev
uv tool install piper-tts          # the voice you hear the simulated robot with
```

The plan model uses an NVIDIA graphics card once `llama-cpp-python` is built for it, see
the README of cramspeech. If `nvcc --version` is older than your compiler supports, name the
newer one, such as `CUDACXX=/usr/local/cuda-12.8/bin/nvcc`.

In the shell that runs the demo, source ROS and the packages of your own workspace only:

```
source /opt/ros/jazzy/setup.bash
source ~/suturo_cram_ws/install/local_setup.bash
source .venv/bin/activate
```

> Use `local_setup.bash`, not `setup.bash`, if your workspace was built on top of another
> RoboKudo workspace. `setup.bash` loads that one too, and it hides the RoboKudo of this
> repository.

The plan model [`wijan/better-plan-v2`](https://huggingface.co/wijan/better-plan-v2) (1.9 GB)
is downloaded on the first run. It is based on Qwen2.5-3B, whose licence allows research
only.

The robot sees through RoboKudo, which runs its GPSR pipeline. The models of that pipeline are in
the ROS package `robokudo_suturo`, which has to be in your workspace.

## 2. Run

From this folder:

```
python test_demo.py                                  # quick check: stored plans, no sound, no plan model, no physics
python demo.py                                       # the four example instructions below
python demo.py "Bring me the milk."                  # your own written instructions, each in quotes
python demo.py --microphone                          # say your instructions into the microphone
python real_demo.py                                  # the same on the real HSR
```

The demo opens MuJoCo with the kitchen and the windows of RoboKudo with what the camera sees;
`--without-windows` keeps them closed. The robot starts outside and drives in once its lidar
sees that the entrance is open, which it always is in the simulation. Without instructions, the operator asks for these four
things, the first three together:

1. "Take a cereal from the cooking table and throw it in the trash, then tell me how many
   cups there are on the desk."
2. "Take a cup from the desk and place it on the cupboard, then greet Robin in the living
   room and say the time."
3. "Tell me what is the biggest object on the coffee table."
4. "Find a milk in the kitchen then take it and bring it to me." The operator names no
   furniture, so the robot looks along the counter top and the kitchen island, to the left,
   the middle and the right of each, until it sees the milk.

The commands are worded like those of the
[official command generator](https://github.com/RoboCupAtHome/CommandGenerator). It names
furniture where the operator knows the place, as in "Take a cup **from the desk**", and only
the room where the robot has to search, as in "Find a milk **in the kitchen**". The robot
does the same:

| The operator names | Where the object is |
|---|---|
| the furniture | the world model tells: `closest_object_in_a_room`, `find_the_room_of_an_object` |
| only the room | the robot searches with its camera: `SearchRoomAction` |

The robot gets its tasks in a short dialog and starts once it has asked for all three:

> **Robot:** How can I help you? Please tell me three tasks, one after the other. I will repeat
> each one. What is the first task?\
> **Operator:** Take a cup from the desk and place it on the cupboard.\
> **Robot:** I understood: Take a cup from the desk and place it on the cupboard. Is that correct?\
> **Operator:** Yes.\
> **Robot:** What is the second task?

After a "no" it asks for the task again, and after anything else for a yes or a no. If it did not
understand a task twice, it says so, goes on with the next one if there is one, and carries out the
others. The words it takes for a yes and a no are `AgreeingWord` and `RefusingWord` in `demo.py`:
to teach it another one, add a line there. Written instructions are agreed to automatically.

Spoken instructions need a microphone that is the default sound input of this computer. The robot
takes what you said once you were silent for 1.5 s. When it is done with the three tasks, it comes
back and asks for the next ones, until you press Ctrl+C. The microphone is muted while the robot
speaks and acts. Everything it hears in between counts, so other people should be quiet then.

You hear the simulated robot on the default sound output of the computer that runs the demo, also
while you watch it in cramera. The voice is "Jenny (Dioco)".

To watch the run in cramera, start the viewer with `cramera`, then run:

```
cramera-live demo.py                                 # with the same options
```

and open <http://127.0.0.1:8711/?live=http://127.0.0.1:8765>. The page waits until the demo has
loaded.

### On the real HSR

`real_demo.py` is the simulated demonstration with other parts: Giskard moves the robot, Pumas
drives its base, also while it searches, and RoboKudo looks through its head camera.

The people and the objects have to stand where `people` and `objects` of `GpsrDemonstration`
say, and the cupboard has to be open. Start AMCL and Pumas on the laser map
`apartment_master1`, and Giskard from this checkout first, and again before every further run, as
Giskard keeps the world of the last one.

Open the door before you start: Giskard does not read the laser of the real HSR yet, so the robot
does not wait for the door as in the simulation. Once inside, it turns a little to the left and
right, so that AMCL corrects where it is.

The robot speaks itself. It holds out what it gives and lets go after 5 s without feeling whether
somebody took it. It drives to where the people should stand and asks RoboKudo whether it sees
somebody there.

## 3. What you can say

Work in progress: add a line for every new sentence.

| You say | The robot |
|---|---|
| "Go to the desk." | drives there |
| "Find a milk in the kitchen then take it and bring it to me." | looks along every surface of the room until it sees the milk, and brings it |
| "Bring me a cup from the desk." | looks up in the world model where on the desk the cup is, and brings it |
| "Take the milk from the kitchen island and put it on the desk." | puts it on a free spot |
| "Throw the bread from the kitchen island in the trash can." | lets go of it above the rim |
| "Give the cup from the desk to the person in the living room." | drives up to the person and gives it to them |
| "Greet the person in the living room." | drives up to the person and greets them |
| "Tell the time to the waving person in the living room." | drives into the room, takes one picture from its edge towards its middle and turns to the person who waves in it |
| "Tell me how many standing persons are in the living room." | drives into the room, counts whom it sees in one picture from its edge towards its middle, comes back and answers |
| "Tell me the pose of the person in the living room." | drives up to the person, looks at them, comes back and answers; the same for their gesture |
| "Tell me what is the biggest object on the coffee table." | looks, comes back and answers |
| "Tell me how many objects are in the kitchen." | looks, comes back and answers |
| "Tell me what time it is." | answers; also the day, its team and who it is |
| "Open the refrigerator." | says that it cannot, as the doors and drawers of the kitchen are fixed |

Several of them fit into one instruction, such as "Throw ..., then tell me ...".

## 4. What happens inside

1. **Listening.** `SpeechRecognizer` writes down what the operator says. The names of the
   objects, furniture and rooms are its hotwords.
2. **Planning.** `PlanModel` looks things up in the world and writes a plan. If it leads to
   furniture that the operator did not name, the robot searches the whole room. If the operator
   said "me" and the last command goes to nobody, it ends with them.
3. **Ordering.** `RoomVisitPlanner` puts the steps of the plan into as few room visits as
   possible. The robot never carries objects for two commands at the same time.
4. **Acting.** `StepMapper` of `cramspeech.execution` turns each step into actions once the step
   before it is done, so they fit the world as it is then. A step that fails is tried once more,
   except a search. If it still cannot be done, the robot says so and leaves out the rest of that
   command. What is still in its hand is put down before it picks up something else. It tells every answer together with what was asked, such as
   "For the first task, the number of cups is 1."

| Plan step | Actions |
|---|---|
| `navigate` to a place | `GetReadyToDriveAction`, `ParkArmsAction`, `PathPlanningNavigateAction` |
| `navigate` to or `find` a person | The same, then `FaceAtAction`, to the person named or to the closest one in the room; where RoboKudo runs, `LookAtAction` and `RoboKudoQueryTask`, whether it sees a person |
| `find` or `count` people who wave, raise an arm, point, stand, sit or lie | a drive to up to 3 m from the middle of the room or furniture, `LookAtAction` towards it and one question to RoboKudo, which gives everybody a number; `find` turns to the one closest to that middle with `FaceAtAction`. Nobody outside the picture is seen, and clothes are not asked for |
| `find_out` the pose or gesture of a person | `FaceAtAction`, `LookAtAction` and one question to RoboKudo; not for names and clothes |
| `find` an object on furniture | `LookAtAction`, then the robot says the room and the furniture. No camera checks it, so the object has to stand where the world model says |
| `find` an object in a room | `SearchRoomAction` over all open surfaces; then the robot says where it found the object |
| `find` the biggest object and the like | `SearchSurfaceAction` on furniture, `SearchRoomAction` in a room |
| `pick_up` | `MoveAndPickUpAction`, after `MoveAndPlaceAction` if something is still in the hand |
| `place` | `MoveAndPlaceAction` with a `ForwardReachingPlaceAction`; on a board of a cupboard, above the rim of a trash can |
| `give` | The drive to the person and `TalkAction`; in simulation nobody moves, so the object is then moved to the closest free spot in the room, as if the person took it |
| `open`, `close` | `MoveAndOpenAction` on the first door, or the first drawer of furniture without a door; `CloseAction` on everything that is open; only without physics and with `scene_joints_movable=True`, which no script here sets |
| `count` objects | `SearchRoomAction` or `SearchSurfaceAction` on open surfaces; the number is that of the world model |
| `say` | `TalkAction`, which logs the sentence or lets the real robot say it; `Speaker` says it on this computer in simulation |
