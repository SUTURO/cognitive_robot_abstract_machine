"""
Toya asks what to bring, hears the answer with hotwords while the microphone is muted for
its own voice, Jenny (Dioco), and repeats it back. It needs a microphone and a loudspeaker
in one room, ``uv sync --extra speech`` and ``uv tool install piper-tts``. From this folder::

    python demo.py               # answer Toya into the microphone
    python demo.py comparison    # Ryan answers: without hotwords, without muting, with both
"""

from __future__ import annotations

import logging
from argparse import ArgumentParser
from contextlib import nullcontext
from dataclasses import dataclass, field
from enum import StrEnum

from cramspeech.piper import PiperVoice, Speaker
from cramspeech.speech_recognizer import BackgroundListener, SpeechRecognizer
from cramspeech.transcription import WhisperTranscriber
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from cramspeech.transcription import Transcript


# %% Operator
@dataclass(kw_only=True)
class ScriptedOperator:
    """
    An operator who says one instruction through the loudspeaker, for a run without a
    person in front of the microphone.
    """

    speaker: Speaker = field(default_factory=lambda: Speaker(voice=PiperVoice.RYAN))
    """
    The voice the instruction is spoken with, another than Toya's.
    """

    instruction: str = (
        "Toya, bring the Spezi, the Apfelschorle and the Knoppers to Dalia."
    )
    """
    What the operator says.
    """


# %% Demonstration
@dataclass(kw_only=True)
class InstructionDemonstration:
    """
    Toya asks for an instruction and repeats back the first sentence it hears, while a
    :class:`~cramspeech.speech_recognizer.BackgroundListener` listens all along.
    """

    recognizer: SpeechRecognizer = field(
        default_factory=lambda: SpeechRecognizer(
            transcriber=WhisperTranscriber(
                hotwords=["Toya", "Spezi", "Apfelschorle", "Knoppers", "Dalia"]
            )
        )
    )
    """
    Hears the operator, with the names and objects of the task as hotwords.
    """

    speaker: Speaker = field(default_factory=Speaker)
    """
    Toya's voice.
    """

    mutes_while_speaking: bool = True
    """
    Whether the microphone is muted while Toya speaks, so Toya does not hear itself.
    """

    operator: ScriptedOperator | None = None
    """
    Speaks the instruction after Toya's question, ``None`` waits for a person to speak.
    """

    question: str = "Hello, I am Toya. What should I bring, and to whom?"
    """
    What Toya asks first.
    """

    timeout: float = 30.0
    """
    Seconds Toya waits for a sentence after its question.
    """

    def run(self) -> Transcript:
        """
        Ask :attr:`question`, take the first sentence heard after it, and repeat it.

        :return: The first sentence heard while and after Toya asked.
        :raises queue.Empty: When nothing is heard within :attr:`timeout`.
        """
        with BackgroundListener(recognizer=self.recognizer) as listener:
            self.say(text=self.question)
            if self.operator is not None:
                self.operator.speaker.say(text=self.operator.instruction)
            instruction = listener.heard.get(timeout=self.timeout)
            self.say(text=f"You said: {instruction.text}")
        return instruction

    def say(self, *, text: str) -> None:
        """
        Speak *text* with Toya's voice, muting the microphone meanwhile when
        :attr:`mutes_while_speaking` is set.
        """
        with (
            self.recognizer.microphone.mute()
            if self.mutes_while_speaking
            else nullcontext()
        ):
            self.speaker.say(text=text)


# %% Comparison
@dataclass(kw_only=True)
class DemonstrationVariant:
    """
    The demonstration with a scripted operator and one of its features switched off, or
    none.
    """

    description: str
    """
    What is switched off, as printed next to the result.
    """

    uses_hotwords: bool
    """
    Whether Whisper is told the names and objects of the task.
    """

    mutes_while_speaking: bool
    """
    Whether the microphone is muted while Toya speaks.
    """

    def run(self) -> Transcript:
        """
        :return: The instruction Toya heard in this variant.
        """
        demonstration = InstructionDemonstration(
            mutes_while_speaking=self.mutes_while_speaking,
            operator=ScriptedOperator(),
        )
        if not self.uses_hotwords:
            demonstration.recognizer.transcriber.hotwords = []
        return demonstration.run()


# %% Running the demo
class DemoMode(StrEnum):
    """
    Who answers Toya, as the command line names it.
    """

    CONVERSATION = "conversation"
    """
    A person answers into the microphone.
    """

    COMPARISON = "comparison"
    """
    A scripted operator answers, once per :class:`DemonstrationVariant`.
    """


def main() -> None:
    """
    Run the demonstration in the :class:`DemoMode` the command line names, and log what
    Toya heard.
    """
    logging.basicConfig(format="%(message)s")
    logger = logging.getLogger(__name__)
    logger.setLevel(logging.INFO)
    parser = ArgumentParser(description="Toya asks what to bring and repeats it back.")
    parser.add_argument(
        "mode",
        nargs="?",
        type=DemoMode,
        choices=list(DemoMode),
        default=DemoMode.CONVERSATION,
    )
    if parser.parse_args().mode == DemoMode.CONVERSATION:
        logger.info("Toya heard: %s", InstructionDemonstration().run().text)
        return
    variants = [
        DemonstrationVariant(
            description="without hotwords",
            uses_hotwords=False,
            mutes_while_speaking=True,
        ),
        DemonstrationVariant(
            description="without muting", uses_hotwords=True, mutes_while_speaking=False
        ),
        DemonstrationVariant(
            description="with both", uses_hotwords=True, mutes_while_speaking=True
        ),
    ]
    logger.info("spoken: %s", ScriptedOperator().instruction)
    for variant in variants:
        logger.info("%s: %s", variant.description, variant.run().text)


if __name__ == "__main__":
    main()
