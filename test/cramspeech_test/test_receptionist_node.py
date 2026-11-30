"""
What the receptionist says on the text-to-speech topic, and how the options of
``receptionist`` become its settings.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from cramspeech.microphone import InputDevice
from cramspeech.receptionist import Receptionist
from cramspeech.receptionist_node import (
    ReceptionistCommandLine,
    ReceptionistOption,
    TopicVoice,
)
from cramspeech.speech_node import CommandLineOption, SpeechTopic
from rclpy.node import Node
from std_msgs.msg import String

from .dataset.stand_ins import AudioDevicesOfADesktop
from .test_speech_node import wait_until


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
def test_command_line_reads_the_model_path_and_guest_count() -> None:
    """
    The model file and the number of guests reach the settings.
    """
    settings = ReceptionistCommandLine.from_arguments(
        arguments=[
            ReceptionistOption.INTRODUCTION_MODEL.value,
            "qwen.gguf",
            ReceptionistOption.GUEST_COUNT.value,
            "3",
            CommandLineOption.DEVICE.value,
            "6",
        ]
    )

    assert settings == ReceptionistCommandLine(
        introduction_model_path=Path("qwen.gguf"), guest_count=3, device=6
    )


def test_command_line_welcomes_as_many_guests_as_a_receptionist_by_default() -> None:
    """
    Without the option, the command welcomes the receptionist's default number of
    guests.
    """
    settings = ReceptionistCommandLine.from_arguments(
        arguments=[ReceptionistOption.INTRODUCTION_MODEL.value, "qwen.gguf"]
    )

    assert settings.guest_count == Receptionist.guest_count


def test_receptionist_follows_the_command_line_settings(rclpy_node: Node) -> None:
    """
    The node, the model file, the microphone and the number of guests follow the
    settings.
    """
    settings = ReceptionistCommandLine(
        introduction_model_path=Path("qwen.gguf"), guest_count=3, device=6
    )

    receptionist = settings.receptionist(context=rclpy_node.context)

    voice = receptionist.conversation.voice
    assert voice.node.get_name() == settings.node_name
    assert (
        receptionist.introduction_model.model_path == settings.introduction_model_path
    )
    assert receptionist.conversation.recognizer.microphone.device == settings.device
    assert receptionist.guest_count == settings.guest_count
    voice.node.destroy_node()


def test_command_line_lists_the_input_devices_without_a_model(
    audio_devices_of_a_desktop: AudioDevicesOfADesktop,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """
    Listing the devices needs none of the options a receptionist needs to run.
    """
    with pytest.raises(SystemExit) as stopped:
        ReceptionistCommandLine.from_arguments(
            arguments=[CommandLineOption.LIST_DEVICES.value]
        )

    printed_lines = capsys.readouterr().out.splitlines()
    assert stopped.value.code == 0
    assert printed_lines == [str(device) for device in InputDevice.list_available()]
