# cramspeech

Speech recognition for CRAM. cramspeech listens to a microphone, finds where somebody spoke and
paused, and transcribes each utterance with [faster-whisper](https://github.com/SYSTRAN/faster-whisper).
A trained language model then turns a heard instruction into plans.

```
Microphone ──blocks──▶ SpeechDetector ──utterance──▶ WhisperTranscriber ──▶ Transcript ──▶ PlanModel
 (sounddevice)          (Silero voice activity)       (faster-whisper)                     (llama.cpp)
└──────────────────────────── SpeechRecognizer ─────────────────────────────┘
```

`SpeechRecognizer` connects the microphone, the detector and the transcriber. `BackgroundListener`
runs it in a thread while a plan goes on. Everything is plain Python and needs no ROS.

## Installation

From the repository root:

```bash
sudo apt install libportaudio2                     # the audio library sounddevice needs
uv sync --extra speech --active --inexact          # --inexact keeps what is already installed
```

The Whisper model is downloaded from Hugging Face on the first transcription and cached in
`~/.cache/huggingface/hub` (`small` is about 480 MB). To fetch it beforehand:

```bash
python -c "import faster_whisper; faster_whisper.download_model('small')"
```

## Quick start

```python
from cramspeech.microphone import InputDevice
from cramspeech.speech_recognizer import SpeechRecognizer

for device in InputDevice.list_available():        # the default input is starred
    print(device)

recognizer = SpeechRecognizer()                    # the default input and Whisper settings
print(recognizer.hear_next_utterance(timeout=10.0).text)
```

## Three ways to listen

| Call | Returns | Use it for |
|---|---|---|
| `hear(duration=5.0)` | what was said in the next 5 s | a fixed recording window |
| `hear_next_utterance(timeout=10.0)` | the first utterance, once its speaker paused | asking one question and waiting for the answer |
| `hear_utterances(stop_requested=event)` | every utterance with words in it, as it ends | listening continuously |

```python
for transcript in recognizer.hear_utterances():    # until you break out of the loop
    print(transcript.text)
    if "goodbye" in transcript.text.lower():
        break                                      # releases the microphone
```

`hear_next_utterance` waits *timeout* seconds for speech to start, and hears speech that has
started to its end.

## Listening in a demo

A CRAM demo runs its plan with `run()`, which returns once the robot is done.
`BackgroundListener` keeps listening meanwhile, in a thread of its own, while its `with`
statement runs, and keeps every sentence until the demo takes it. In `coraplex/demos/coraplex_hsr_mujoco_demo`, next to `demo.py`:

```python
from demo import MilkTransportDemonstration

from cramspeech.speech_recognizer import BackgroundListener, SpeechRecognizer
from cramspeech.transcription import WhisperTranscriber

recognizer = SpeechRecognizer(transcriber=WhisperTranscriber(hotwords=["milk", "table"]))
print(recognizer.hear_next_utterance(timeout=30.0).text)   # "Bring the milk to the table."

with BackgroundListener(recognizer=recognizer) as listener:   # hears the operator meanwhile
    MilkTransportDemonstration().run()
    for transcript in listener.take_heard_sentences():          # also while the plan runs
        print("Said during the transport:", transcript.text)
```

Leaving the `with` statement stops listening at the next block, also during silence, and releases
the microphone, also when the plan fails. When the microphone stops delivering audio, for
example because it was unplugged, `take_heard_sentences` raises `MicrophoneStopped` once every
sentence heard before was taken, and leaving the `with` statement raises it too. A listener
that already listens refuses to be entered again with `AlreadyListening`.

Without the thread, pass a `threading.Event` to `hear_utterances(stop_requested=event)` and set
it from another thread. Listening ends at the next block, after a transcription under way.

## Not hearing the robot itself

Wrap everything the robot says in `recognizer.microphone.mute()`. Audio recorded meanwhile is
dropped, together with the block of `block_duration` that was being recorded when the mute
ended, and with an utterance that was under way when the mute began, also when the recognizer is
still busy with an earlier utterance. Mutes may overlap, also from several threads, and the
microphone stays muted until the last one ends. A recording of `hear(duration=...)` that
overlaps a mute is silence:

```python
with recognizer.microphone.mute():
    say_on_the_robot("I see a cup and two bottles.")
    wait_until_spoken()
```

On the HSR the sentence goes to `/talk_request` as a `tmc_voice_msgs/msg/Voice`. The robot reports
no end of speaking, so wait inside the mute until the sentence is over.

## Changing the parameters of the pipeline

Every part is a dataclass, so a parameter is a keyword argument where the part is created. A
part left out gets its defaults, so `SpeechRecognizer(detector=SpeechDetector(pause_duration=0.7))`
changes only the pause and keeps the default microphone and Whisper settings. Set
`model_size` and `compute_type` before the first transcription: Whisper is loaded once, then, with
those two. Every other setting is read each time it is used.

```python
from cramspeech.microphone import Microphone
from cramspeech.speech_detection import SpeechDetector
from cramspeech.speech_recognizer import SpeechRecognizer
from cramspeech.transcription import (
    WhisperComputeType,
    WhisperLanguage,
    WhisperModelSize,
    WhisperTranscriber,
)

recognizer = SpeechRecognizer(
    microphone=Microphone(device="ReSpeaker"),
    transcriber=WhisperTranscriber(
        model_size=WhisperModelSize.BASE,          # faster than small, less accurate
        language=WhisperLanguage.GERMAN,
        beam_size=5,
        compute_type=WhisperComputeType.FLOAT16,   # on a graphics card
        hotwords=["Toya", "dishwasher tab"],
    ),
    detector=SpeechDetector(
        speech_threshold=0.7,                      # a noisy room
        pause_duration=0.7,                        # answer sooner after the speaker stops
    ),
    block_duration=0.25,
)
```

### Microphone

| Parameter | Default | Meaning |
|---|---|---|
| `device` | `None`, the system's default input | index, or any unique part of the name `InputDevice.list_available()` shows |
| `device_sample_rate` | `None`, records at the rate asked for | a multiple of the rate asked for, such as `48000` for 16 kHz audio. Set it when recording fails with `Invalid sample rate`, as on many onboard sound cards that only record at 44.1 or 48 kHz |

### Speech detection (`SpeechDetector`)

| Parameter | Default | Meaning | Change it when |
|---|---|---|---|
| `speech_threshold` | `0.6` | Silero score from which a frame counts as speech, 0 to 1 | noise is taken for speech (raise) or quiet speakers are missed (lower) |
| `pause_duration` | `1.5` s | silence that ends an utterance | replies come too late (lower) or speakers get cut off mid-sentence (raise) |
| `kept_before_speech` | `0.4` s | audio kept before the first speech, so the first word is not clipped | first words go missing (raise) |
| `maximum_duration` | `30.0` s | longest utterance, longer speech is cut there | long instructions get cut (raise) |

### Transcription (`WhisperTranscriber`)

| Parameter | Default | Meaning | Change it when |
|---|---|---|---|
| `model_size` | `SMALL` | `TINY`, `BASE` or `SMALL` | transcription is too slow (smaller) |
| `language` | `ENGLISH` | `ENGLISH` or `GERMAN` | the speakers use the other language |
| `beam_size` | `8` | candidate transcriptions kept while decoding | transcription is too slow (lower, `1` is fastest) |
| `compute_type` | `INT8` | `INT8` (CPU), `FLOAT16` (graphics card), `FLOAT32` (most accurate, slowest) | Whisper runs on a graphics card |
| `hotwords` | none | words and phrases the speech is likely to hold | names or objects are heard as similar words |

faster-whisper keeps only the first 223 [tokens](https://github.com/SYSTRAN/faster-whisper/blob/v1.2.1/faster_whisper/transcribe.py)
of the hotwords (see `get_prompt`), half of Whisper's context of 448 tokens, and drops the rest
without warning. With its comma an English word takes about 2 tokens and a German compound up to
6, so about 90 English or 40 German hotwords fit. List the most important ones first, and keep to
the words the current task expects: hotwords make Whisper prefer a word, they do not guarantee
it. To count the tokens of a list:

```python
transcriber = WhisperTranscriber(hotwords=["Toya", "dishwasher tab"])
hotwords = " " + ", ".join(transcriber.hotwords)
print(len(transcriber.model.hf_tokenizer.encode(hotwords, add_special_tokens=False).ids))
```

Whisper runs on a graphics card by itself when faster-whisper finds one, and on the CPU otherwise.

### Listening (`SpeechRecognizer`)

| Parameter | Default | Meaning |
|---|---|---|
| `block_duration` | `0.25` s | audio between two searches for a finished utterance. It is also how fast a stop takes effect |

## Plans from an instruction

`PlanModel` turns a spoken instruction into plans with a trained language model in GGUF format,
run by [llama.cpp](https://github.com/ggml-org/llama.cpp):

```python
from pathlib import Path

from cramspeech.inference.plan_model import ComputeDevice, PlanModel

plan_model = PlanModel(
    model_path=Path("plan-q4.gguf"),
    device=ComputeDevice.GPU,                      # the default, falls back to the CPU
    maximum_output_token_count=1024,               # longer plans need more
)

transcript = recognizer.hear_next_utterance(timeout=10.0)
instruction_plans = plan_model.write_plans(instruction=transcript.text)
for plan in instruction_plans.plans:               # one plan per task of the instruction
    print(plan.summary)
    for step in plan.steps:
        print(" ", step.action, step.object_name, step.location, step.person, step.text)
```

- The model can only write what [`plan_grammar.gbnf`](src/cramspeech/inference/resources/plan_grammar.gbnf)
  allows: the plan format it was trained on, with any words for objects, locations and people.
- The model is loaded on the first instruction and then kept.
- llama-cpp-python, which the CRAM workspace already installs for robokudo, runs on the CPU as
  installed. With an NVIDIA graphics card and the CUDA toolkit, rebuild it once with CUDA, and
  again after every llama-cpp-python update:

  ```bash
  CMAKE_ARGS="-DGGML_CUDA=on" uv sync --extra speech --active --inexact \
      --reinstall-package llama-cpp-python --no-cache
  ```

## Introductions

`cramspeech.inference.introduction_model.IntroductionModel` reads a guest's name and favourite
drink from an answer. It downloads its model from Hugging Face on first use
(`Qwen/Qwen2.5-1.5B-Instruct-GGUF`, about 1 GB) into `~/.cache/huggingface/hub`, so it never
lands in the repository. It knows the drinks in
[`known_drinks.csv`](src/cramspeech/inference/resources/known_drinks.csv) and writes them as
spelled there, and it accepts any other drink too.

The [human-robot interaction demo](demo/human_robot_interaction/README.md) uses it: Toya
welcomes guests and introduces them to each other, speaking through the robot over ROS.

## Carrying out a plan

`StepMapper` turns the steps of a plan into coraplex actions, one step after the other, since what
a step needs depends on what the world looks like by then. It needs the extra `execution` and a
ROS 2 installation, which coraplex uses:

```python
from cramspeech.execution.introduction import RobotIntroduction
from cramspeech.execution.named_world import NamedWorld
from cramspeech.execution.step_mapper import StepMapper
from cramspeech.planning_core.exceptions import PlanLanguageError
from cramspeech.planning_core.plan_language import InstructionPlan, SayStep, SayToken

snapshot = NamedWorld(world=world).read_snapshot()     # what the plan has to be written for
plan = InstructionPlan.read_python_text(text=text_of_the_plan)
if isinstance(plan, PlanLanguageError):                # the text is no plan
    raise plan

for command in plan.commands:
    mapper = StepMapper(
        context=context,                               # the world and the robot
        operator=operator,                             # the Human who gives the instructions
        introduction=RobotIntroduction(
            greeting="Hello!",
            about_myself="I am Toya.",
            team_name="We are team SUTURO.",
            team_country="We are from Germany.",
            team_affiliation="We are from the University of Bremen.",
        ),
    )
    for step in command.steps:
        actions = mapper.create_actions(step=step)
        if isinstance(actions, SayToken):              # what to say instead of acting
            run(mapper.create_actions(step=SayStep(text=actions)))
            break
        run(actions)                                   # before the next step is mapped
```

- `NamedWorld` names furniture after its body, so that a person can say "coffee table" and not
  just "table".
- The robot drives to rooms, furniture and people, searches, counts, picks up, places, opens,
  closes and talks. It offers an object to a person but does not let go of it.
- With a full hand, it puts the object down to open a door and picks it up again.
- It knows people by their name, the one who gives the instructions as `operator` and anybody
  else as `person`. Any other step becomes `SayToken.CANNOT_DO`.

With `asks_robokudo_for_people=True`, the robot also finds and counts people who wave, raise an
arm, point, sit, stand or lie, and finds out the posture or the gesture of a person. RoboKudo has
to be asked for them before such a step is mapped:

```python
from coraplex.perception import RoboKudoQuerying

query = mapper.create_person_query(step=step)
if query is not None:
    run(mapper.create_look_at_people(step=step))
    mapper.remember_people(
        step=step,
        designators=RoboKudoQuerying(ros_node=ros_node).ask(
            requested=query.to_object_designator()
        ),
    )
actions = mapper.create_actions(step=step)
```

The robot looks once, from up to three meters away, so it neither finds nor counts anybody who is
hidden, outside the picture or more than 3.5 meters away.

RoboKudo does not say who somebody is. Whoever it sees within `person_tolerance` (1 meter) of the
operator is not found as somebody else, and only somebody it sees within that distance of where a
person is known to be is described as that person.

## Testing on a laptop

`cramspeech.piper.Speaker` says sentences on the laptop with a [Piper](https://github.com/OHF-Voice/piper1-gpl)
voice, the engine the HSR speaks with, so answers and self-hearing can be tried without the
robot. It is for testing only: on the robot, speak through its speech node.
The demo in `demo/demo.py` puts it together: Toya asks, hears the answer with hotwords while it
mutes itself, and compares runs without hotwords and without muting.

Install Piper, which runs as its own program, with:

```bash
uv tool install piper-tts                          # puts the program `piper` on the PATH
```

```python
from cramspeech.piper import PiperVoice, Speaker

speaker = Speaker()                                # Toya's voice, `PiperVoice.JENNY`
# speaker = Speaker(voice=PiperVoice.RYAN)         # an American man
with recognizer.microphone.mute():
    speaker.say(text="Hello, I am Toya.")          # returns once the sentence was played
```

A voice downloads into `~/.cache/huggingface/hub` on first use, like the Whisper models, and
is not downloaded again. Each voice has its own license, in its `MODEL_CARD` in
[`rhasspy/piper-voices`](https://huggingface.co/rhasspy/piper-voices). Jenny allows commercial use
and asks to be credited as "Jenny (Dioco)" wherever it speaks. Ryan is CC BY-NC-SA 4.0, for non-commercial use only.

The tests replace the microphone, the models and Piper with stand-ins, so they need no audio
hardware or download. One test of the world reader needs the meshes of the `iai_apartment` package,
and those of carrying out a plan need coraplex, ROS 2 and the HSR description. From the repository
root:

```bash
CRAM_ORM_BUILD=never python -m pytest test/cramspeech_test
```

## Errors

| Exception | Raised when |
|---|---|
| `NothingHeard` | nobody starts speaking within the timeout of `hear_next_utterance` |
| `MicrophoneStopped` | the input device stops delivering audio, for example when it is unplugged |
| `SampleRateMismatch` | a recording reaches a model at a sample rate the model does not take |
| `AlreadyListening` | a `BackgroundListener` that already listens is entered again |
| `PiperNotInstalled` | `Speaker.say` finds no `piper` program on the `PATH` |

They all live in `cramspeech.exceptions`.
