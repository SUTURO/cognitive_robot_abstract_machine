# Human-robot interaction demo

Toya welcomes guests. It greets each guest, learns the guest's name and favourite drink,
answers, and tells every later guest about the guests who came before:

> **Toya:** Hi, I'm Toya, nice to meet you. What's your name and what is your favourite drink?\
> **Guest:** I'm Anna and I really like ice tea.\
> **Toya:** Hmmm... I can't drink iced tea, but nice to meet you, Anna. I will wait here for the next guest.\
> **Second guest:** Hello!\
> **Toya:** Hi, I'm Toya, … \
> **Second guest:** Ben, and I love milk.\
> **Toya:** Hmmm... I can't drink milk, but nice to meet you, Ben. Ben, this is Anna. Their favourite drink is iced tea.

`demo.py` holds what Toya says and in which order, the voices it speaks with and the
conversation turns, and starts it with the settings of the command line.

## Voices

`--voice` chooses how Toya speaks. Every voice mutes the microphone with `Microphone.mute()`
while it speaks, so the robot never hears itself.

- `robot` (`RobotVoice`) speaks through the HSR's speech engine, like RoboKudo's
  `DetectedObjectsAnnouncer`: a `tmc_voice_msgs/msg/Voice` in English. Where the engine offers
  the action `/talk_request_action`, the microphone is muted until the sentence has been
  spoken. Otherwise the sentence is published on `/talk_request` and the microphone stays muted
  for the expected speaking time: `speech_delay` (1 s) plus `seconds_per_word` (0.45 s) per
  word. The message types come from the robot's ROS workspace
  (`source ~/hsr_core/install/setup.bash`).
- `tts-text` (`TextTopicVoice`) publishes plain `std_msgs/String` on `/tts_text`, for a
  text-to-speech node on a laptop, muted for the expected speaking time like above.
- `loudspeaker` (`LoudspeakerVoice`) speaks on this computer with
  `cramspeech.piper.Speaker`, muted until the sentence has been played, without ROS.

## Before the first run

From the repository root, in the Python environment the demo runs in:

```bash
sudo apt install libportaudio2
uv sync --extra speech --active --inexact
```

On the first run, Whisper (`small`, about 480 MB) and the instruct model (about 1 GB) are
downloaded into `~/.cache/huggingface/hub`.

## Running it in PyCharm

1. PyCharm has to see ROS. Start it from a terminal in which ROS is sourced:

   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/hsr_core/install/setup.bash    # on the robot's computer: the HSR's message types
   pycharm &                               # or however PyCharm is started on this computer
   ```

2. Choose the Python environment of the step above as the project interpreter.
3. Open `demo.py` and press Run (the green triangle next to `if __name__ == "__main__":`).
4. To pass options, open *Run → Edit Configurations…* and write them into *Script parameters*,
   for example `--device 4` or `--voice loudspeaker`.

From a terminal, the same is `python cramspeech/demo/human_robot_interaction/demo.py`.

## Options

| Option | Default | Meaning |
|---|---|---|
| `--voice` | `robot` | `robot`: the HSR's speech engine; `tts-text`: plain text on `/tts_text`; `loudspeaker`: Piper on this computer |
| `--device` | the system's input | index or name of the microphone `--list-devices` shows |
| `--list-devices` | | prints the microphones and exits |
| `--device-sample-rate` | 16000 | for microphones that cannot record at 16000 Hz, such as 48000 |
| `--guest-count` | 2 | how many guests Toya welcomes |
| `--introduction-model` | downloaded Qwen 2.5 1.5B | another GGUF file in the chat format of Qwen |
| `--model-size`, `--compute-type`, `--language` | `small`, `int8`, `en` | Whisper's settings |

- When a guest leaves out the name or the drink, Toya asks for only that. After
  `question_count` questions without an answer, `GuestNotUnderstood` is raised.
- After a guest, Toya waits until somebody speaks before greeting the next guest.
- When Whisper fails with `libcublas.so.12` missing, set the environment variable
  `CUDA_VISIBLE_DEVICES=` (empty) in the run configuration, so Whisper runs on the CPU.
