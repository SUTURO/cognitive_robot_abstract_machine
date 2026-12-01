"""
Talking with a person: saying sentences with the microphone muted, and hearing the
person's answers.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from contextlib import closing
from dataclasses import dataclass, field


from cramspeech.microphone import Microphone
from cramspeech.piper import Speaker
from cramspeech.speech_recognizer import SpeechRecognizer


# %% Voice
@dataclass(kw_only=True)
class Voice(ABC):
    """
    Says sentences out loud, keeping the microphone muted while it speaks so the robot
    never hears itself.
    """

    @abstractmethod
    def say(self, *, sentence: str) -> None:
        """
        Say *sentence* and return once it has been spoken, the microphone muted
        meanwhile.

        :param sentence: The text to say.
        """


@dataclass(kw_only=True)
class LoudspeakerVoice(Voice):
    """
    Says sentences on this computer's loudspeaker with a Piper voice, the microphone
    muted meanwhile so the robot never hears itself.
    """

    speaker: Speaker = field(default_factory=Speaker)
    """
    Speaks the sentences.
    """

    microphone: Microphone
    """
    The microphone that is muted while a sentence is spoken.
    """

    def say(self, *, sentence: str) -> None:
        """
        Say *sentence* and return once it has been played.

        :raises PiperNotInstalled: When no ``piper`` program is on the ``PATH``.
        """
        with self.microphone.mute():
            self.speaker.say(text=sentence)


# %% Conversation
@dataclass(kw_only=True)
class Conversation:
    """
    A spoken exchange in turns: the robot says something, then hears the answer.
    """

    voice: Voice
    """
    Says the robot's sentences.
    """

    recognizer: SpeechRecognizer
    """
    Hears and transcribes what is said.
    """

    def say(self, *, sentences: list[str]) -> None:
        """
        Say *sentences* as one text, so they are spoken in order without a break.

        :param sentences: The sentences to say, in order.
        """
        self.voice.say(sentence=" ".join(sentences))

    def hear_answer(self, *, timeout: float) -> str | None:
        """
        Listen for what somebody says.

        The robot's voice mutes the microphone while it speaks, so what is heard is
        somebody else.

        :param timeout: Seconds of audio without speech starting after which nobody
            answered.
        :return: The words of the first utterance that holds any, ``None`` when nobody
            answered.
        :raises MicrophoneStopped: When the microphone stops delivering audio.
        """
        transcripts = self.recognizer.hear_utterances_until_quiet(timeout=timeout)
        with closing(transcripts):
            for transcript in transcripts:
                if transcript.text:
                    return transcript.text
        return None
