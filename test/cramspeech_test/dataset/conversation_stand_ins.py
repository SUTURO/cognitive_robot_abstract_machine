"""
Stand-ins for the robot's voice and for a speech recognizer that hears scripted answers,
so conversations run without a text-to-speech node, a microphone or Whisper.
"""

from __future__ import annotations

# %% Imports
from dataclasses import dataclass, field

from cramspeech.conversation import Voice
from cramspeech.microphone import Microphone
from cramspeech.speech_recognizer import SpeechRecognizer
from cramspeech.transcription import Transcript, WhisperTranscriber
from typing_extensions import Iterator


# %% Voice
@dataclass(kw_only=True)
class VoiceWritingDownSentences(Voice):
    """
    Keeps every sentence instead of saying it.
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
