"""
What the receptionist says on the text-to-speech topic, and how the options of
``receptionist`` become its settings.
"""

from __future__ import annotations

import time
from pathlib import Path

import pytest
from cramspeech.conversation import LoudspeakerVoice
from cramspeech.microphone import InputDevice
from cramspeech.receptionist import Receptionist
from cramspeech.receptionist_node import (
    ReceptionistCommandLine,
    ReceptionistOption,
    SpeechTopic,
    TopicVoice,
    VoiceKind,
)
from rclpy.node import Node
from std_msgs.msg import String
from typing_extensions import Callable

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
def test_voice_publishes_each_sentence_on_the_text_to_speech_topic(
    rclpy_node: Node,
) -> None:
    """
    The robot's text-to-speech node receives the sentence as the text of one message.
    """
    received: list[str] = []
    rclpy_node.create_subscription(
        String,
        SpeechTopic.TEXT_TO_SAY,
        lambda message: received.append(message.data),
        10,
    )
    voice = TopicVoice(node=rclpy_node)
    sentence = "Hmmm... I can't drink cola, but nice to meet you, Anna."

    voice.say(sentence=sentence)
    wait_until(lambda: received == [sentence])

    assert received == [sentence]


# %% Command line
def test_command_line_reads_the_receptionist_options() -> None:
    """
    The model file, the voice, the number of guests and the device reach the settings.
    """
    settings = ReceptionistCommandLine.from_arguments(
        arguments=[
            ReceptionistOption.INTRODUCTION_MODEL.value,
            "qwen.gguf",
            ReceptionistOption.VOICE.value,
            VoiceKind.LOUDSPEAKER.value,
            ReceptionistOption.GUEST_COUNT.value,
            "3",
            ReceptionistOption.DEVICE.value,
            "6",
            ReceptionistOption.DEVICE_SAMPLE_RATE.value,
            "48000",
        ]
    )

    assert settings == ReceptionistCommandLine(
        introduction_model_path=Path("qwen.gguf"),
        voice_kind=VoiceKind.LOUDSPEAKER,
        guest_count=3,
        device=6,
        device_sample_rate=48000,
    )


def test_command_line_defaults_to_the_robots_voice_and_guest_count() -> None:
    """
    Without the options, the robot's text-to-speech node speaks and the command welcomes
    the receptionist's default number of guests.
    """
    settings = ReceptionistCommandLine.from_arguments(
        arguments=[ReceptionistOption.INTRODUCTION_MODEL.value, "qwen.gguf"]
    )

    assert settings.voice_kind is VoiceKind.ROBOT
    assert settings.guest_count == Receptionist.guest_count


def test_command_line_lists_the_input_devices_without_a_model(
    audio_devices_of_a_desktop: AudioDevicesOfADesktop,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """
    Listing the devices needs none of the options a receptionist needs to run.
    """
    with pytest.raises(SystemExit) as stopped:
        ReceptionistCommandLine.from_arguments(
            arguments=[ReceptionistOption.LIST_DEVICES.value]
        )

    printed_lines = capsys.readouterr().out.splitlines()
    assert stopped.value.code == 0
    assert printed_lines == [str(device) for device in InputDevice.list_available()]


def test_receptionist_follows_the_command_line_settings(rclpy_node: Node) -> None:
    """
    The node, the model file, the microphone and the number of guests follow the
    settings, and Whisper expects the robot's name and the known drinks.
    """
    settings = ReceptionistCommandLine(
        introduction_model_path=Path("qwen.gguf"),
        guest_count=3,
        device=6,
        device_sample_rate=48000,
    )

    receptionist = settings.receptionist(context=rclpy_node.context)

    voice = receptionist.conversation.voice
    microphone = receptionist.conversation.recognizer.microphone
    transcriber = receptionist.conversation.recognizer.transcriber
    assert voice.node.get_name() == settings.node_name
    assert (
        receptionist.introduction_model.model_path == settings.introduction_model_path
    )
    assert microphone.device == settings.device
    assert microphone.device_sample_rate == settings.device_sample_rate
    assert receptionist.guest_count == settings.guest_count
    assert transcriber.hotwords == [
        receptionist.robot_name,
        *receptionist.introduction_model.known_drinks,
    ]
    voice.node.destroy_node()


def test_loudspeaker_voice_mutes_the_recognizers_microphone(rclpy_node: Node) -> None:
    """
    Speaking on this computer mutes the very microphone the receptionist listens with.
    """
    settings = ReceptionistCommandLine(
        introduction_model_path=Path("qwen.gguf"), voice_kind=VoiceKind.LOUDSPEAKER
    )

    receptionist = settings.receptionist(context=rclpy_node.context)

    voice = receptionist.conversation.voice
    assert isinstance(voice, LoudspeakerVoice)
    assert voice.microphone is receptionist.conversation.recognizer.microphone
