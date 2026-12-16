"""
Stand-ins for the robot's voice and for a speech recognizer that hears scripted answers,
so conversations run without a text-to-speech node, a microphone or Whisper.
"""

from __future__ import annotations

# %% Imports
from dataclasses import dataclass, field

import numpy as np
from cramspeech.microphone import Microphone
from krrood.patterns.called_positionally import called_positionally
from cramspeech.speech_recognizer import SpeechRecognizer
from cramspeech.transcription import Transcript, WhisperTranscriber
from typing_extensions import Iterator

from .demo_modules import HumanRobotInteractionDemoModule

demo = HumanRobotInteractionDemoModule.DEMO.load()


# %% Mute
def is_muted(microphone: Microphone) -> bool:
    """
    :param microphone: The microphone to look at.
    :return: Whether a :meth:`Microphone.mute` of *microphone* is running.
    """
    return microphone.begun_mute_count > microphone.ended_mute_count


# %% Voice
@dataclass(kw_only=True)
class VoiceWritingDownSentences(demo.Voice):
    """
    Keeps every sentence instead of saying it.
    """

    microphone: Microphone = field(default_factory=Microphone)
    """
    Never muted, since nothing is said.
    """

    sentences: list[str] = field(default_factory=list)
    """
    Everything said, in order.
    """

    def say(self, *, sentence: str) -> None:
        self.sentences.append(sentence)


# %% Speech recognizer
@dataclass(kw_only=True)
class RecognizerHearingScriptedTurns(SpeechRecognizer):
    """
    Hears, each time it listens, the next turn of a script: the transcripts of the
    utterances heard before the room went quiet.
    """

    turns: list[list[str]]
    """
    Per listening, the text of each utterance heard, in order; an empty turn is silence
    until the timeout.
    """

    microphone: Microphone = field(default_factory=Microphone)
    """
    Never opened.
    """

    transcriber: WhisperTranscriber = field(default_factory=WhisperTranscriber)
    """
    Never run.
    """

    timeouts: list[float] = field(default_factory=list)
    """
    The timeout of each listening, in order.
    """

    def hear_utterances_until_quiet(self, *, timeout: float) -> Iterator[Transcript]:
        """
        :return: The transcripts of the next turn of :attr:`turns`.
        """
        turn = self.turns[len(self.timeouts)]
        self.timeouts.append(timeout)
        for text in turn:
            yield Transcript(text=text)


# %% Loudspeaker
@dataclass(kw_only=True)
class LoudspeakerNotingMutes:
    """
    Takes the place of :func:`sounddevice.play` and :func:`sounddevice.wait`: plays
    nothing aloud and notes, for each played audio, whether a microphone was muted.
    """

    microphone: Microphone
    """
    The microphone whose mute is noted.
    """

    muted_while_playing: list[bool] = field(default_factory=list)
    """
    Per :meth:`play` call, in call order, whether :attr:`microphone` was muted.
    """

    @called_positionally
    def play(self, data: np.ndarray, samplerate: int) -> None:
        """
        Note whether :attr:`microphone` is muted instead of playing *data*.
        """
        self.muted_while_playing.append(is_muted(self.microphone))

    def wait(self) -> None:
        """
        Returns at once, since nothing is playing.
        """
