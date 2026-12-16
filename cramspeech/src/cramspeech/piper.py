"""
Speaking with a Piper voice on this computer, for testing without the robot.
"""

from __future__ import annotations

import json
import shutil
import subprocess
from dataclasses import dataclass
from enum import StrEnum
from functools import cached_property
from pathlib import Path

import huggingface_hub
import numpy as np
import sounddevice
from cramspeech.exceptions import PiperNotInstalled
from krrood.patterns.classproperty import classproperty
from typing_extensions import Any


# %% Piper
class PiperCommandLine(StrEnum):
    """
    The parts of a ``piper`` call that speaks a sentence read from standard input.

    ``piper`` comes with the ``piper-tts`` package, for example from
    ``uv tool install piper-tts``.
    """

    PROGRAM = "piper"
    """
    The program, which must be on the ``PATH``.
    """

    MODEL = "--model"
    """
    Followed by the voice's ``.onnx`` model.
    """

    RAW_OUTPUT = "--output-raw"
    """
    Writes the speech to standard output as mono 16-bit samples, without a WAV header.
    """


# %% Piper voices
class PiperVoiceFile(StrEnum):
    """
    The files that make up a Piper voice, each as the suffix of the voice's name.
    """

    MODEL = ".onnx"
    """
    The voice's neural network.
    """

    CONFIGURATION = ".onnx.json"
    """
    The voice's settings, such as its sample rate.
    """


class PiperVoice(StrEnum):
    """
    The Piper voices the speaker can speak with, each by its name in the voice
    repository.
    """

    JENNY = "en_GB-jenny_dioco-medium"
    """
    A British English woman, to be credited as "Jenny (Dioco)" wherever it speaks, as
    its dataset's license asks. Commercial use is permitted.
    """

    RYAN = "en_US-ryan-medium"
    """
    An American English man, licensed CC BY-NC-SA 4.0, so for non-commercial use only.
    """

    @classproperty
    def repository(cls) -> str:
        """
        :return: The Hugging Face repository that holds every voice.
        """
        return "rhasspy/piper-voices"

    def download(self, *, file: PiperVoiceFile) -> Path:
        """
        Fetch a file of this voice into the Hugging Face cache, unless it is there.

        :param file: Which file of the voice to fetch.
        :return: Where the file is in the cache.
        """
        language_code, speaker, quality = self.value.split("-")
        language_family = language_code.split("_")[0]
        filename = (
            f"{language_family}/{language_code}/{speaker}/{quality}/{self.value}{file}"
        )
        return Path(
            huggingface_hub.hf_hub_download(repo_id=self.repository, filename=filename)
        )


@dataclass(kw_only=True)
class VoiceConfiguration:
    """
    The part of a Piper voice's ``.onnx.json`` configuration the speaker needs.
    """

    sample_rate: int
    """
    Samples per second of the voice's speech, in hertz.
    """

    @classmethod
    def from_json(cls, *, payload: dict[str, Any]) -> VoiceConfiguration:
        """
        :param payload: The parsed ``.onnx.json`` file.
        """
        return cls(sample_rate=payload["audio"]["sample_rate"])


# %% Speaker
@dataclass(kw_only=True)
class Speaker:
    """
    Says sentences out loud on this computer's default output with a Piper voice, which
    is downloaded on first use.
    """

    voice: PiperVoice = PiperVoice.JENNY
    """
    The voice that speaks.
    """

    @cached_property
    def voice_model(self) -> Path:
        """
        The ``.onnx`` model of :attr:`voice`.
        """
        return self.voice.download(file=PiperVoiceFile.MODEL)

    @cached_property
    def voice_configuration(self) -> VoiceConfiguration:
        """
        The configuration of :attr:`voice`.
        """
        path = self.voice.download(file=PiperVoiceFile.CONFIGURATION)
        return VoiceConfiguration.from_json(payload=json.loads(path.read_text()))

    def say(self, *, text: str) -> None:
        """
        Speak *text* and return once it has been played.

        :raises PiperNotInstalled: When no ``piper`` program is on the ``PATH``.
        :raises subprocess.CalledProcessError: When Piper fails.
        """
        if shutil.which(PiperCommandLine.PROGRAM) is None:
            raise PiperNotInstalled(program=PiperCommandLine.PROGRAM)
        # Piper reads the configuration next to the model, so fetch it first.
        sample_rate = self.voice_configuration.sample_rate
        piper = subprocess.run(
            [
                PiperCommandLine.PROGRAM,
                PiperCommandLine.MODEL,
                str(self.voice_model),
                PiperCommandLine.RAW_OUTPUT,
            ],
            input=text.encode(),
            stdout=subprocess.PIPE,
            check=True,
        )
        speech = np.frombuffer(piper.stdout, dtype=np.int16)
        sounddevice.play(speech, samplerate=sample_rate)
        sounddevice.wait()
