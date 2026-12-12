"""
Saying sentences through the HSR's speech engine and through a text-to-speech node
reading plain text, with the microphone muted meanwhile.
"""

from __future__ import annotations

import importlib.util
import time

import pytest
import rclpy

from cramspeech.microphone import Microphone
from rclpy.node import Node
from std_msgs.msg import String
from typing_extensions import Callable, Generator

from .dataset.conversation_stand_ins import is_muted
from .dataset.demo_modules import HumanRobotInteractionDemoModule
from .dataset.robot_speech_stand_ins import (
    ExecutorDoingNothing,
    SleepNotingMutes,
    SpeechEngine,
    TalkRequestAction,
    VoiceMessage,
)


demo = HumanRobotInteractionDemoModule.DEMO.load()
RobotVoice = demo.RobotVoice
RobotVoiceMessagesUnavailable = demo.RobotVoiceMessagesUnavailable
TextToSpeechTopic = demo.TextToSpeechTopic
TextTopicVoice = demo.TextTopicVoice


# %% Helpers
def wait_until(condition: Callable[[], bool], timeout: float = 2.0) -> None:
    """
    Wait for messages to be delivered by the node's executor thread.

    :param condition: Holds once the expected messages arrived.
    :param timeout: Seconds after which the test goes on regardless.
    """
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.01)


# %% Voice
@pytest.fixture
def voice_node(rclpy_node: Node) -> Generator[Node]:
    """
    A node of its own for the voice, as the demo creates one, beside the node
    :func:`rclpy_node` spins for the text-to-speech node.
    """
    node = rclpy.create_node("voice", context=rclpy_node.context)
    yield node
    node.destroy_node()


@pytest.fixture
def waits_while_muted(monkeypatch: pytest.MonkeyPatch) -> SleepNotingMutes:
    """
    Replaces waiting with a stand-in that returns at once and notes the waits made while
    its microphone is muted, for the duration of a test.
    """
    waits = SleepNotingMutes(microphone=Microphone())
    monkeypatch.setattr(time, "sleep", waits.sleep)
    return waits


def test_text_voice_publishes_and_stays_muted_while_the_sentence_is_spoken(
    rclpy_node: Node, voice_node: Node, waits_while_muted: SleepNotingMutes
) -> None:
    """
    The text-to-speech node receives the sentence as one message, and the microphone
    stays muted for as long as saying it is expected to take, and for the echo after.
    """
    received: list[str] = []
    rclpy_node.create_subscription(
        String,
        TextToSpeechTopic.TEXT,
        lambda message: received.append(message.data),
        10,
    )
    voice = TextTopicVoice(node=voice_node, microphone=waits_while_muted.microphone)
    sentence = "Hmmm... I can't drink cola, but nice to meet you, Anna."

    voice.say(sentence=sentence)
    wait_until(lambda: received == [sentence])

    assert received == [sentence]
    assert waits_while_muted.muted_waits == [
        voice.speaking_duration(sentence=sentence),
        voice.echo_duration,
    ]


def test_speaking_takes_longer_for_more_words(voice_node: Node) -> None:
    """
    The expected speaking time is the speech node's delay and a share for every word.
    """
    voice = TextTopicVoice(node=voice_node, microphone=Microphone())
    sentence = "Nice to meet you, Anna."

    duration = voice.speaking_duration(sentence=sentence)

    assert duration == voice.speech_delay + 5 * voice.seconds_per_word


@pytest.fixture
def robots_speech_engine(
    monkeypatch: pytest.MonkeyPatch, waits_while_muted: SleepNotingMutes
) -> SpeechEngine:
    """
    Makes the robot's voice find stand-ins of the HSR's message types and talk to a
    stand-in of its speech engine, which offers its action and notes the mutes of the
    microphone the waits are noted for, for the duration of a test.
    """
    engine = SpeechEngine(microphone=waits_while_muted.microphone)
    module = demo
    monkeypatch.setattr(importlib.util, "find_spec", lambda package: object())
    monkeypatch.setattr(module, "get_message", lambda message_type: VoiceMessage)
    monkeypatch.setattr(module, "get_action", lambda action_type: TalkRequestAction)
    monkeypatch.setattr(module, "ActionClient", engine.action_client)
    monkeypatch.setattr(module, "SingleThreadedExecutor", ExecutorDoingNothing)
    return engine


def test_robot_voice_speaks_to_the_end_with_the_microphone_muted(
    robots_speech_engine: SpeechEngine, waits_while_muted: SleepNotingMutes
) -> None:
    """
    Where the speech engine offers its action, the sentence goes to it in English while
    the microphone is muted until the echo has passed, and nothing is published on its
    topic.
    """
    microphone = robots_speech_engine.microphone
    voice = RobotVoice(node=robots_speech_engine.node(), microphone=microphone)
    sentence = "Hi, I'm Toya, nice to meet you."

    voice.say(sentence=sentence)

    assert robots_speech_engine.spoken_through_action == [
        VoiceMessage(language=VoiceMessage.ENGLISH, sentence=sentence)
    ]
    assert robots_speech_engine.muted_while_speaking == [True]
    assert not is_muted(microphone)
    assert robots_speech_engine.published == []
    assert waits_while_muted.muted_waits == [voice.echo_duration]


def test_robot_voice_publishes_where_the_engine_offers_no_action(
    robots_speech_engine: SpeechEngine, waits_while_muted: SleepNotingMutes
) -> None:
    """
    Without the speech engine's action, the sentence is published in English on its
    topic, and the microphone stays muted for as long as saying it is expected to take.
    """
    robots_speech_engine.offers_action = False
    voice = RobotVoice(
        node=robots_speech_engine.node(), microphone=robots_speech_engine.microphone
    )
    sentence = "Hi, I'm Toya, nice to meet you."

    voice.say(sentence=sentence)

    assert robots_speech_engine.published == [
        VoiceMessage(language=VoiceMessage.ENGLISH, sentence=sentence)
    ]
    assert robots_speech_engine.spoken_through_action == []
    assert waits_while_muted.muted_waits == [
        voice.speaking_duration(sentence=sentence),
        voice.echo_duration,
    ]


def test_robot_voice_needs_the_robots_message_package(
    rclpy_node: Node, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    Without the robot's ROS workspace sourced, the robot's voice says what is missing
    instead of failing later.
    """
    monkeypatch.setattr(importlib.util, "find_spec", lambda package: None)

    with pytest.raises(RobotVoiceMessagesUnavailable):
        RobotVoice(node=rclpy_node, microphone=Microphone())
