"""
Tests for how the robot says its sentences in simulation.

Run them from the repository's root::

    pytest coraplex/demos/suturo_pick_and_place_challenge/speech/tests/voice_test.py
"""

from __future__ import annotations

from dataclasses import dataclass, field

import pytest
from krrood.patterns.called_positionally import called_positionally

from speech.exceptions import SpeechSynthesizerMissing
from speech.speech_synthesizer import SpeechSynthesizer
from speech.voice import LocalSpeakerVoice

# %% recording instead of speaking


@dataclass(kw_only=True)
class RecordingLogger:
    """
    Keeps what is logged.
    """

    sentences: list[str] = field(default_factory=list)
    """
    What was logged as information.
    """

    warnings: list[str] = field(default_factory=list)
    """
    What was logged as a warning.
    """

    @called_positionally
    def info(self, message: str) -> None:
        """
        :param message: The information to keep.
        """
        self.sentences.append(message)

    @called_positionally
    def warning(self, message: str) -> None:
        """
        :param message: The warning to keep.
        """
        self.warnings.append(message)


@dataclass(kw_only=True)
class NodeWithRecordingLogger:
    """
    Stands in for a ROS node, of which a voice only uses the logger.
    """

    logger: RecordingLogger = field(default_factory=RecordingLogger)
    """
    Keeps what is logged through the node.
    """

    def get_logger(self) -> RecordingLogger:
        """
        :return: :attr:`logger`.
        """
        return self.logger


@dataclass(kw_only=True)
class RecordingSynthesizer(SpeechSynthesizer):
    """
    Keeps the sentences instead of saying them.
    """

    is_available: bool = True
    """
    Whether the synthesizer counts as installed.
    """

    has_sound: bool = True
    """
    Whether saying a sentence succeeds.
    """

    said_sentences: list[str] = field(default_factory=list)
    """
    The sentences, in the order they were to be said.
    """

    @property
    def is_installed(self) -> bool:
        """
        Differs from :meth:`~speech.speech_synthesizer.SpeechSynthesizer.is_installed`
        in answering :attr:`is_available`.
        """
        return self.is_available

    def say(self, *, sentence: str) -> bool:
        """
        Differs from :meth:`~speech.speech_synthesizer.SpeechSynthesizer.say` in making
        no sound.
        """
        self.said_sentences.append(sentence)
        return self.has_sound


@pytest.fixture
def node() -> NodeWithRecordingLogger:
    """
    The node the voice logs through.
    """
    return NodeWithRecordingLogger()


# %% the speaker of this computer


def test_each_sentence_is_logged_and_said(node: NodeWithRecordingLogger) -> None:
    """
    The sentences are said in order, without a warning.
    """
    synthesizer = RecordingSynthesizer()
    voice = LocalSpeakerVoice(ros_node=node, synthesizer=synthesizer)
    sentences = ["first sentence", "second sentence"]

    for sentence in sentences:
        voice.say(sentence=sentence)

    assert synthesizer.said_sentences == sentences
    assert node.logger.sentences == sentences
    assert node.logger.warnings == []


def test_without_a_synthesizer_the_sentences_are_only_logged(
    node: NodeWithRecordingLogger,
) -> None:
    """
    The voice warns once, however many sentences follow, and does not stop the plan.
    """
    synthesizer = RecordingSynthesizer(is_available=False)
    voice = LocalSpeakerVoice(ros_node=node, synthesizer=synthesizer)
    sentences = ["first sentence", "second sentence"]

    for sentence in sentences:
        voice.say(sentence=sentence)

    assert synthesizer.said_sentences == []
    assert node.logger.sentences == sentences
    assert node.logger.warnings == [
        str(SpeechSynthesizerMissing(program=synthesizer.program))
    ]


def test_a_sentence_that_cannot_be_said_does_not_stop_the_plan(
    node: NodeWithRecordingLogger,
) -> None:
    """
    A synthesizer that fails, as without a sound system, leads to a warning only.
    """
    voice = LocalSpeakerVoice(
        ros_node=node, synthesizer=RecordingSynthesizer(has_sound=False)
    )

    voice.say(sentence="unheard sentence")

    assert node.logger.sentences == ["unheard sentence"]
    assert len(node.logger.warnings) == 1


# %% the synthesizer


@pytest.mark.parametrize(("program", "is_said"), [("true", True), ("false", False)])
def test_a_sentence_is_said_if_the_program_succeeds(
    program: str, is_said: bool
) -> None:
    """
    The commands ``true`` and ``false`` stand in for a program that succeeds and one
    that fails.
    """
    synthesizer = SpeechSynthesizer(program=program)

    assert synthesizer.is_installed
    assert synthesizer.say(sentence="sentence") == is_said


def test_a_program_that_does_not_exist_is_not_installed() -> None:
    """
    A computer without the program is recognised before a sentence is said.
    """
    assert not SpeechSynthesizer(program="no-such-speech-synthesizer").is_installed
