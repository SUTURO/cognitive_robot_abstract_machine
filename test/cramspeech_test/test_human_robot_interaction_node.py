"""
What the robot says on the text-to-speech topic, and how the options of ``human-robot-
interaction`` become its settings.
"""

from __future__ import annotations

import time
from pathlib import Path

import pytest
import importlib.util

import cramspeech.human_robot_interaction_node
from cramspeech.conversation import LoudspeakerVoice
from cramspeech.exceptions import RobotVoiceMessagesUnavailable
from cramspeech.microphone import InputDevice, Microphone
from cramspeech.human_robot_interaction import HumanRobotInteraction
from cramspeech.human_robot_interaction_node import (
    HumanRobotInteractionCommandLine,
    InteractionOption,
    RobotVoice,
    TextTopicVoice,
    TextToSpeechTopic,
    VoiceKind,
)
from rclpy.node import Node
from std_msgs.msg import String
from typing_extensions import Callable

from .dataset.robot_speech_stand_ins import (
    ExecutorDoingNothing,
    SleepNotingMutes,
    SpeechEngine,
    TalkRequestAction,
    VoiceMessage,
)
from .dataset.stand_ins import AudioDevicesOfADesktop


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
def waits_while_muted(monkeypatch: pytest.MonkeyPatch) -> SleepNotingMutes:
    """
    Replaces waiting with a stand-in that returns at once and notes the waits made while
    its microphone is muted, for the duration of a test.
    """
    waits = SleepNotingMutes(microphone=Microphone())
    monkeypatch.setattr(time, "sleep", waits.sleep)
    return waits


def test_text_voice_publishes_and_stays_muted_while_the_sentence_is_spoken(
    rclpy_node: Node, waits_while_muted: SleepNotingMutes
) -> None:
    """
    The text-to-speech node receives the sentence as one message, and the microphone
    stays muted for as long as saying it is expected to take.
    """
    received: list[str] = []
    rclpy_node.create_subscription(
        String,
        TextToSpeechTopic.TEXT,
        lambda message: received.append(message.data),
        10,
    )
    voice = TextTopicVoice(node=rclpy_node, microphone=waits_while_muted.microphone)
    sentence = "Hmmm... I can't drink cola, but nice to meet you, Anna."

    voice.say(sentence=sentence)
    wait_until(lambda: received == [sentence])

    assert received == [sentence]
    assert waits_while_muted.muted_waits == [voice.speaking_duration(sentence=sentence)]


def test_speaking_takes_longer_for_more_words(rclpy_node: Node) -> None:
    """
    The expected speaking time is the speech node's delay and a share for every word.
    """
    voice = TextTopicVoice(node=rclpy_node, microphone=Microphone())
    sentence = "Nice to meet you, Anna."

    duration = voice.speaking_duration(sentence=sentence)

    assert duration == voice.speech_delay + 5 * voice.seconds_per_word


@pytest.fixture
def robots_speech_engine(monkeypatch: pytest.MonkeyPatch) -> SpeechEngine:
    """
    Makes the robot's voice find stand-ins of the HSR's message types and talk to a
    stand-in of its speech engine, which offers its action, for the duration of a test.
    """
    engine = SpeechEngine(microphone=Microphone())
    module = cramspeech.human_robot_interaction_node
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
    the microphone is muted, and nothing is published on its topic.
    """
    microphone = robots_speech_engine.microphone
    voice = RobotVoice(node=robots_speech_engine.node(), microphone=microphone)
    sentence = "Hi, I'm Toya, nice to meet you."

    voice.say(sentence=sentence)

    assert robots_speech_engine.spoken_through_action == [
        VoiceMessage(language=VoiceMessage.ENGLISH, sentence=sentence)
    ]
    assert robots_speech_engine.muted_while_speaking == [True]
    assert microphone.begun_mute_count == microphone.ended_mute_count
    assert robots_speech_engine.published == []
    assert waits_while_muted.muted_waits == []


def test_robot_voice_publishes_where_the_engine_offers_no_action(
    robots_speech_engine: SpeechEngine, waits_while_muted: SleepNotingMutes
) -> None:
    """
    Without the speech engine's action, the sentence is published in English on its
    topic, and the microphone stays muted for as long as saying it is expected to take.
    """
    robots_speech_engine.offers_action = False
    voice = RobotVoice(
        node=robots_speech_engine.node(), microphone=waits_while_muted.microphone
    )
    sentence = "Hi, I'm Toya, nice to meet you."

    voice.say(sentence=sentence)

    assert robots_speech_engine.published == [
        VoiceMessage(language=VoiceMessage.ENGLISH, sentence=sentence)
    ]
    assert robots_speech_engine.spoken_through_action == []
    assert waits_while_muted.muted_waits == [voice.speaking_duration(sentence=sentence)]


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


def test_command_line_reads_the_interaction_options() -> None:
    """
    The model file, the voice, the number of guests and the device reach the settings.
    """
    settings = HumanRobotInteractionCommandLine.from_arguments(
        arguments=[
            InteractionOption.INTRODUCTION_MODEL.value,
            "qwen.gguf",
            InteractionOption.VOICE.value,
            VoiceKind.LOUDSPEAKER.value,
            InteractionOption.GUEST_COUNT.value,
            "3",
            InteractionOption.DEVICE.value,
            "6",
            InteractionOption.DEVICE_SAMPLE_RATE.value,
            "48000",
        ]
    )

    assert settings == HumanRobotInteractionCommandLine(
        introduction_model_path=Path("qwen.gguf"),
        voice_kind=VoiceKind.LOUDSPEAKER,
        guest_count=3,
        device=6,
        device_sample_rate=48000,
    )


def test_command_line_defaults_to_the_robots_voice_and_the_downloaded_model() -> None:
    """
    Without options, the robot's speech engine speaks, the model is downloaded rather
    than given, and the interaction's default number of guests is welcomed.
    """
    settings = HumanRobotInteractionCommandLine.from_arguments(arguments=[])

    assert settings == HumanRobotInteractionCommandLine()
    assert settings.voice_kind is VoiceKind.ROBOT
    assert settings.introduction_model_path is None
    assert settings.guest_count == HumanRobotInteraction.guest_count


def test_command_line_lists_the_input_devices_without_a_model(
    audio_devices_of_a_desktop: AudioDevicesOfADesktop,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """
    Listing the devices needs none of the options an interaction needs to run.
    """
    with pytest.raises(SystemExit) as stopped:
        HumanRobotInteractionCommandLine.from_arguments(
            arguments=[InteractionOption.LIST_DEVICES.value]
        )

    printed_lines = capsys.readouterr().out.splitlines()
    assert stopped.value.code == 0
    assert printed_lines == [str(device) for device in InputDevice.list_available()]


def test_interaction_follows_the_command_line_settings(rclpy_node: Node) -> None:
    """
    The node, the model file, the microphone and the number of guests follow the
    settings, and Whisper is given no hotwords, so it hears any drink freely.
    """
    settings = HumanRobotInteractionCommandLine(
        introduction_model_path=Path("qwen.gguf"),
        voice_kind=VoiceKind.TEXT_TOPIC,
        guest_count=3,
        device=6,
        device_sample_rate=48000,
    )

    interaction = settings.human_robot_interaction(context=rclpy_node.context)

    voice = interaction.conversation.voice
    microphone = interaction.conversation.recognizer.microphone
    transcriber = interaction.conversation.recognizer.transcriber
    assert voice.node.get_name() == settings.node_name
    assert interaction.introduction_model.model_path == settings.introduction_model_path
    assert microphone.device == settings.device
    assert microphone.device_sample_rate == settings.device_sample_rate
    assert interaction.guest_count == settings.guest_count
    assert transcriber.hotwords == []
    voice.node.destroy_node()


def test_loudspeaker_voice_mutes_the_recognizers_microphone(rclpy_node: Node) -> None:
    """
    Speaking on this computer mutes the very microphone the interaction listens with.
    """
    settings = HumanRobotInteractionCommandLine(
        introduction_model_path=Path("qwen.gguf"), voice_kind=VoiceKind.LOUDSPEAKER
    )

    interaction = settings.human_robot_interaction(context=rclpy_node.context)

    voice = interaction.conversation.voice
    assert isinstance(voice, LoudspeakerVoice)
    assert voice.microphone is interaction.conversation.recognizer.microphone
