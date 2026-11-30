"""
The ``receptionist`` command, with which the robot welcomes guests, speaking either
through the robot's text-to-speech node or on this computer's loudspeaker. This module
needs a sourced ROS installation.
"""

from __future__ import annotations

import argparse
import signal
import sys
import time
from dataclasses import dataclass, field
from enum import StrEnum
from pathlib import Path
from types import FrameType

import rclpy
from krrood.patterns.called_positionally import called_positionally
from krrood.patterns.classproperty import classproperty
from rclpy.context import Context
from rclpy.node import Node
from rclpy.publisher import Publisher
from std_msgs.msg import String

from cramspeech.conversation import Conversation, LoudspeakerVoice, Voice
from cramspeech.inference.introduction_model import IntroductionModel
from cramspeech.microphone import InputDevice, Microphone
from cramspeech.receptionist import Receptionist
from cramspeech.speech_recognizer import SpeechRecognizer
from cramspeech.transcription import (
    WhisperComputeType,
    WhisperLanguage,
    WhisperModelSize,
    WhisperTranscriber,
)


# %% Topics
class SpeechTopic(StrEnum):
    """
    The ROS topics the receptionist uses.
    """

    TEXT_TO_SAY = "/tts_text"
    """
    Sentences the robot's text-to-speech node says out loud.
    """


# %% Voice
@dataclass(kw_only=True)
class TopicVoice(Voice):
    """
    Says sentences by publishing them on :attr:`SpeechTopic.TEXT_TO_SAY`, which the
    robot's text-to-speech node speaks out loud.
    """

    node: Node
    """
    The ROS node the publisher belongs to.
    """

    message_queue_depth: int = 10
    """
    Number of messages the publisher keeps for a subscriber that falls behind.
    """

    speech_node_timeout: float = 5.0
    """
    Seconds to wait for the text-to-speech node to subscribe before saying something.
    """

    publisher: Publisher = field(init=False)
    """
    Publishes the sentences.
    """

    @classproperty
    def subscriber_check_interval(cls) -> float:
        """
        :return: Seconds between two checks whether the text-to-speech node subscribed.
        """
        return 0.05

    def __post_init__(self) -> None:
        """
        Advertise :attr:`SpeechTopic.TEXT_TO_SAY` on :attr:`node`.
        """
        self.publisher = self.node.create_publisher(
            String, SpeechTopic.TEXT_TO_SAY, self.message_queue_depth
        )

    def say(self, *, sentence: str) -> None:
        """
        Publish *sentence*, after waiting up to :attr:`speech_node_timeout` for the
        text-to-speech node to subscribe, so the first sentence is not lost.
        """
        deadline = time.monotonic() + self.speech_node_timeout
        while (
            self.publisher.get_subscription_count() == 0 and time.monotonic() < deadline
        ):
            time.sleep(self.subscriber_check_interval)
        if self.publisher.get_subscription_count() == 0:
            self.node.get_logger().warning(
                f"Nobody listens on {SpeechTopic.TEXT_TO_SAY}, so nobody says: {sentence}"
            )
        self.node.get_logger().info(f"Saying: {sentence}")
        self.publisher.publish(String(data=sentence))


class VoiceKind(StrEnum):
    """
    Where the receptionist's sentences are spoken.
    """

    ROBOT = "robot"
    """
    By the robot's text-to-speech node, through :class:`TopicVoice`.
    """

    LOUDSPEAKER = "loudspeaker"
    """
    On this computer's loudspeaker with Piper, through :class:`LoudspeakerVoice`.
    """


# %% Command line
class ReceptionistOption(StrEnum):
    """
    The options of ``receptionist``.
    """

    INTRODUCTION_MODEL = "--introduction-model"
    """
    Sets :attr:`ReceptionistCommandLine.introduction_model_path`.
    """

    VOICE = "--voice"
    """
    Sets :attr:`ReceptionistCommandLine.voice_kind`.
    """

    GUEST_COUNT = "--guest-count"
    """
    Sets :attr:`ReceptionistCommandLine.guest_count`.
    """

    DEVICE = "--device"
    """
    Sets :attr:`ReceptionistCommandLine.device`.
    """

    DEVICE_SAMPLE_RATE = "--device-sample-rate"
    """
    Sets :attr:`ReceptionistCommandLine.device_sample_rate`.
    """

    LIST_DEVICES = "--list-devices"
    """
    Prints the available input devices instead of welcoming guests.
    """

    MODEL_SIZE = "--model-size"
    """
    Sets :attr:`ReceptionistCommandLine.model_size`.
    """

    COMPUTE_TYPE = "--compute-type"
    """
    Sets :attr:`ReceptionistCommandLine.compute_type`.
    """

    LANGUAGE = "--language"
    """
    Sets :attr:`ReceptionistCommandLine.language`.
    """


@dataclass(kw_only=True)
class ReceptionistCommandLine:
    """
    The settings of a receptionist started from the command line.
    """

    introduction_model_path: Path
    """
    The GGUF file of the instruct model that reads a guest's name and favourite drink.
    """

    voice_kind: VoiceKind = VoiceKind.ROBOT
    """
    Where the receptionist's sentences are spoken.
    """

    guest_count: int = Receptionist.guest_count
    """
    How many guests the robot welcomes before it stops.
    """

    device: int | str | None = None
    """
    Index or name of the input device as ``python -m sounddevice`` lists it, ``None``
    for the system's default input.
    """

    device_sample_rate: int | None = None
    """
    Samples per second the input device records at, ``None`` for Whisper's own rate.
    """

    model_size: WhisperModelSize = WhisperModelSize.SMALL
    """
    Which Whisper model transcribes the speech.
    """

    compute_type: WhisperComputeType = WhisperComputeType.INT8
    """
    Number format the Whisper model runs in.
    """

    language: WhisperLanguage = WhisperLanguage.ENGLISH
    """
    The language the Whisper model expects the speech in.
    """

    node_name: str = "receptionist"
    """
    Name of the ROS node that publishes what the robot says.
    """

    @classproperty
    def signal_exit_status_base(cls) -> int:
        """
        :return: The number shells add to a signal's number to report a process that
            the signal ended.
        """
        return 128

    @classmethod
    def run(cls) -> None:
        """
        Read the settings from the command line and welcome the guests, until all are
        welcomed or the process is stopped by Ctrl+C or SIGTERM.

        Stopping releases the microphone and shuts down ROS.
        """
        settings = cls.from_arguments(arguments=sys.argv[1:])
        for stop_signal in (signal.SIGINT, signal.SIGTERM):
            signal.signal(stop_signal, cls.stop)
        with Context() as context:
            settings.receptionist(context=context).welcome_guests()

    @classmethod
    @called_positionally
    def stop(cls, signal_number: int, frame: FrameType | None) -> None:
        """
        Exit with the status shells give a process the signal ended, unwinding the
        receptionist so it releases the microphone.

        :param signal_number: The signal that stops the receptionist.
        :param frame: The frame the signal interrupted.
        """
        sys.exit(cls.signal_exit_status_base + signal_number)

    @classmethod
    def from_arguments(cls, *, arguments: list[str]) -> ReceptionistCommandLine:
        """
        Read the settings, or print the input devices and exit when they were asked
        for, whatever else the command line holds.

        :param arguments: The command line after the program name.
        :return: The settings the options set, the defaults for the others.
        """
        device_listing = argparse.ArgumentParser(add_help=False)
        device_listing.add_argument(
            ReceptionistOption.LIST_DEVICES, action="store_true"
        )
        if device_listing.parse_known_args(arguments)[0].list_devices:
            print("\n".join(str(device) for device in InputDevice.list_available()))
            sys.exit(0)
        options = cls.argument_parser().parse_args(arguments)
        device = options.device
        return cls(
            introduction_model_path=options.introduction_model,
            voice_kind=options.voice,
            guest_count=options.guest_count,
            device=int(device) if device is not None and device.isdigit() else device,
            device_sample_rate=options.device_sample_rate,
            model_size=options.model_size,
            compute_type=options.compute_type,
            language=options.language,
        )

    @classmethod
    def argument_parser(cls) -> argparse.ArgumentParser:
        """
        :return: The parser of every option of ``receptionist``, its defaults those of
            this class.
        """
        defaults = cls(introduction_model_path=Path())
        parser = argparse.ArgumentParser(
            description="Greet guests, learn each guest's name and favourite drink, "
            "and introduce them to the guests who came later."
        )
        parser.add_argument(
            ReceptionistOption.INTRODUCTION_MODEL,
            type=Path,
            required=True,
            help="GGUF file of an instruct model in the chat format of Qwen",
        )
        parser.add_argument(
            ReceptionistOption.VOICE,
            type=VoiceKind,
            choices=list(VoiceKind),
            default=defaults.voice_kind,
            help=f"{VoiceKind.ROBOT}: publish on {SpeechTopic.TEXT_TO_SAY}; "
            f"{VoiceKind.LOUDSPEAKER}: speak here with Piper, the microphone muted "
            f"meanwhile (default: {defaults.voice_kind})",
        )
        parser.add_argument(
            ReceptionistOption.GUEST_COUNT,
            type=int,
            default=defaults.guest_count,
            help=f"how many guests to welcome (default: {defaults.guest_count})",
        )
        parser.add_argument(
            ReceptionistOption.DEVICE,
            default=defaults.device,
            help=f"index, or any unique part of the name, of the input device "
            f"{ReceptionistOption.LIST_DEVICES} shows (default: the system's input)",
        )
        parser.add_argument(
            ReceptionistOption.DEVICE_SAMPLE_RATE,
            type=int,
            default=defaults.device_sample_rate,
            help="samples per second the input device records at, for devices that "
            "cannot record at 16000 Hz, such as 48000",
        )
        parser.add_argument(
            ReceptionistOption.LIST_DEVICES,
            action="store_true",
            help="print the input devices, the default one starred, and exit",
        )
        parser.add_argument(
            ReceptionistOption.MODEL_SIZE,
            type=WhisperModelSize,
            choices=list(WhisperModelSize),
            default=defaults.model_size,
            help=f"Whisper model (default: {defaults.model_size})",
        )
        parser.add_argument(
            ReceptionistOption.COMPUTE_TYPE,
            type=WhisperComputeType,
            choices=list(WhisperComputeType),
            default=defaults.compute_type,
            help=f"number format of the model (default: {defaults.compute_type})",
        )
        parser.add_argument(
            ReceptionistOption.LANGUAGE,
            type=WhisperLanguage,
            choices=list(WhisperLanguage),
            default=defaults.language,
            help=f"language of the speech (default: {defaults.language})",
        )
        return parser

    def receptionist(self, *, context: Context) -> Receptionist:
        """
        :param context: The initialized ROS context the node joins.
        :return: A receptionist with these settings, not greeting yet. Whisper is told
            to expect the robot's name and the known drinks.
        """
        introduction_model = IntroductionModel(model_path=self.introduction_model_path)
        microphone = Microphone(
            device=self.device, device_sample_rate=self.device_sample_rate
        )
        recognizer = SpeechRecognizer(
            microphone=microphone,
            transcriber=WhisperTranscriber(
                model_size=self.model_size,
                language=self.language,
                compute_type=self.compute_type,
                hotwords=[Receptionist.robot_name, *introduction_model.known_drinks],
            ),
        )
        return Receptionist(
            conversation=Conversation(
                voice=self.voice(context=context, microphone=microphone),
                recognizer=recognizer,
            ),
            introduction_model=introduction_model,
            guest_count=self.guest_count,
        )

    def voice(self, *, context: Context, microphone: Microphone) -> Voice:
        """
        :param context: The initialized ROS context a :class:`TopicVoice`'s node joins.
        :param microphone: The microphone a :class:`LoudspeakerVoice` mutes.
        :return: The voice of :attr:`voice_kind`.
        """
        if self.voice_kind is VoiceKind.LOUDSPEAKER:
            return LoudspeakerVoice(microphone=microphone)
        return TopicVoice(node=rclpy.create_node(self.node_name, context=context))
