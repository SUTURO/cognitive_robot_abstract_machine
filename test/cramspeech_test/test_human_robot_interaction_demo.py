"""
How the options of the human-robot interaction demo become its settings, and how the
settings become the interaction.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from cramspeech.microphone import InputDevice
from rclpy.node import Node

from .dataset.demo_modules import HumanRobotInteractionDemoModule
from .dataset.stand_ins import AudioDevicesOfADesktop

demo = HumanRobotInteractionDemoModule.DEMO.load()


# %% Command line
def test_command_line_reads_the_interaction_options() -> None:
    """
    The model file, the voice, the number of guests and the device reach the settings.
    """
    settings = demo.HumanRobotInteractionDemo.from_arguments(
        arguments=[
            demo.InteractionOption.INTRODUCTION_MODEL.value,
            "qwen.gguf",
            demo.InteractionOption.VOICE.value,
            demo.VoiceKind.LOUDSPEAKER.value,
            demo.InteractionOption.GUEST_COUNT.value,
            "3",
            demo.InteractionOption.DEVICE.value,
            "6",
            demo.InteractionOption.DEVICE_SAMPLE_RATE.value,
            "48000",
        ]
    )

    assert settings == demo.HumanRobotInteractionDemo(
        introduction_model_path=Path("qwen.gguf"),
        voice_kind=demo.VoiceKind.LOUDSPEAKER,
        guest_count=3,
        device=6,
        device_sample_rate=48000,
    )


def test_command_line_defaults_to_the_robots_voice_and_the_downloaded_model() -> None:
    """
    Without options, the robot's speech engine speaks, the model is downloaded rather
    than given, and the interaction's default number of guests is welcomed.
    """
    settings = demo.HumanRobotInteractionDemo.from_arguments(arguments=[])

    assert settings == demo.HumanRobotInteractionDemo()
    assert settings.voice_kind is demo.VoiceKind.ROBOT
    assert settings.introduction_model_path is None
    assert settings.guest_count == demo.HumanRobotInteraction.guest_count


def test_command_line_lists_the_input_devices_without_a_model(
    audio_devices_of_a_desktop: AudioDevicesOfADesktop,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """
    Listing the devices needs none of the options an interaction needs to run.
    """
    with pytest.raises(SystemExit) as stopped:
        demo.HumanRobotInteractionDemo.from_arguments(
            arguments=[demo.InteractionOption.LIST_DEVICES.value]
        )

    printed_lines = capsys.readouterr().out.splitlines()
    assert stopped.value.code == 0
    assert printed_lines == [str(device) for device in InputDevice.list_available()]


def test_interaction_follows_the_command_line_settings(rclpy_node: Node) -> None:
    """
    The node, the model file, the microphone and the number of guests follow the
    settings.
    """
    settings = demo.HumanRobotInteractionDemo(
        introduction_model_path=Path("qwen.gguf"),
        voice_kind=demo.VoiceKind.TEXT_TOPIC,
        guest_count=3,
        device=6,
        device_sample_rate=48000,
    )

    interaction = settings.human_robot_interaction(context=rclpy_node.context)

    voice = interaction.conversation.voice
    microphone = interaction.conversation.recognizer.microphone
    assert voice.node.get_name() == settings.node_name
    assert interaction.introduction_model.model_path == settings.introduction_model_path
    assert microphone.device == settings.device
    assert microphone.device_sample_rate == settings.device_sample_rate
    assert interaction.guest_count == settings.guest_count
    voice.node.destroy_node()


def test_loudspeaker_voice_mutes_the_recognizers_microphone(rclpy_node: Node) -> None:
    """
    Speaking on this computer mutes the very microphone the interaction listens with.
    """
    settings = demo.HumanRobotInteractionDemo(
        introduction_model_path=Path("qwen.gguf"), voice_kind=demo.VoiceKind.LOUDSPEAKER
    )

    interaction = settings.human_robot_interaction(context=rclpy_node.context)

    voice = interaction.conversation.voice
    assert isinstance(voice, demo.LoudspeakerVoice)
    assert voice.microphone is interaction.conversation.recognizer.microphone
