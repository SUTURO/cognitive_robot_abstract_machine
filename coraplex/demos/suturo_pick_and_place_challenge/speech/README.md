# Speech

How the robot says a sentence between two parts of its plan. Pick the class in `voice.py` that fits where the demo runs:

| Class | What it does | Needs |
|---|---|---|
| `LocalSpeakerVoice` | says the sentence on your computer's speaker, for simulation | `spd-say` |
| `RobotVoice` | says it with the speech engine of the real robot (Toya) | `tmc_voice_msgs` from the robot's workspace |
| `LoggingVoice` | makes no sound | nothing |

All three also log the sentence, and return only once it is said. Nothing else has to be started, neither on your computer
nor on Toya. `ros_node` is the ROS node of your demo:

```python
from speech.voice import LocalSpeakerVoice

voice = LocalSpeakerVoice(ros_node=ros_node)
voice.say(sentence="I will drive to the dining table.")
```

`create_voice` in [`m1/demonstration.py`](../m1/demonstration.py) shows how to choose between them.

## In simulation

`spd-say` usually comes with Ubuntu Desktop, but not with Docker, WSL or Ubuntu Server. Without it, `LocalSpeakerVoice`
warns once and only logs. To install it and to check that it is heard:

```bash
sudo apt install speech-dispatcher
spd-say "hello"
```

## On the real robot

`RobotVoice` sends the sentence to the `/talk_request_action` action, which Toya's speech engine serves. If nothing
answers, it waits 2 seconds, warns and leaves the sentence unsaid, so the demo goes on.

`RobotVoice` from this folder has not been tried on Toya yet.

## Tests

From the root of the repository; they make no sound:

```bash
python -m pytest coraplex/demos/suturo_pick_and_place_challenge/speech/tests
```
