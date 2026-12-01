"""
The ``human-robot-interaction`` command, with which the robot welcomes guests, speaking through the
HSR's speech engine, a text-to-speech node reading plain text, or this computer's
loudspeaker. This module needs a sourced ROS installation.
"""

from __future__ import annotations

import argparse
import importlib.util
import signal
import sys
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from functools import cached_property
from enum import StrEnum
from pathlib import Path
from types import FrameType

import rclpy
from krrood.patterns.called_positionally import called_positionally
from krrood.patterns.classproperty import classproperty
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.publisher import Publisher
from rosidl_runtime_py.utilities import get_action, get_message
from std_msgs.msg import String
from typing_extensions import Any

from cramspeech.conversation import Conversation, LoudspeakerVoice, Voice
from cramspeech.exceptions import RobotVoiceMessagesUnavailable
from cramspeech.inference.introduction_model import (
    DefaultIntroductionModel,
    IntroductionModel,
)
from cramspeech.microphone import InputDevice, Microphone
from cramspeech.human_robot_interaction import HumanRobotInteraction
from cramspeech.speech_recognizer import SpeechRecognizer
from cramspeech.transcription import (
    WhisperComputeType,
    WhisperLanguage,
    WhisperModelSize,
    WhisperTranscriber,
)


# %% Speech interfaces
class TextToSpeechTopic(StrEnum):
    """
    The topic a text-to-speech node on a laptop reads plain sentences from.
    """

    TEXT = "/tts_text"
    """
    Sentences as ``std_msgs/String``.
    """


class RobotSpeechInterface(StrEnum):
    """
    The inputs of the HSR's speech engine, whose message types the robot's ROS workspace
    provides.
    """

    TOPIC = "/talk_request"
    """
    Topic the speech engine reads sentences from, returning nothing once spoken.
    """

    MESSAGE = "tmc_voice_msgs/msg/Voice"
    """
    Message type of a sentence with its language.
    """

    ACTION = "/talk_request_action"
    """
    Action the speech engine finishes once the sentence has been spoken.
    """

    ACTION_TYPE = "tmc_voice_msgs/action/TalkRequest"
    """
    Action type of :attr:`ACTION`.
    """


# %% Voices
@dataclass(kw_only=True)
class PublishingVoice(Voice, ABC):
    """
    Says sentences by publishing them on a topic a text-to-speech node reads. The node
    does not tell when it has finished, so the microphone stays muted for as long as
    saying the sentence is expected to take.
    """

    node: Node
    """
    The ROS node the publisher belongs to.
    """

    microphone: Microphone
    """
    The microphone that is muted while a sentence is spoken.
    """

    speech_delay: float = 1.0
    """
    Seconds the text-to-speech node is expected to take before it starts speaking a
    published sentence.
    """

    seconds_per_word: float = 0.45
    """
    Seconds the text-to-speech node is expected to take to speak one word.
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

    @property
    @abstractmethod
    def topic(self) -> str:
        """
        :return: The topic the text-to-speech node reads.
        """

    @property
    @abstractmethod
    def message_type(self) -> type:
        """
        :return: The message class the text-to-speech node reads.
        """

    @abstractmethod
    def message(self, *, sentence: str) -> Any:
        """
        :param sentence: The text to say.
        :return: *sentence* as a message of :attr:`message_type`.
        """

    def __post_init__(self) -> None:
        """
        Advertise :attr:`topic` on :attr:`node`.
        """
        self.publisher = self.node.create_publisher(
            self.message_type, self.topic, self.message_queue_depth
        )

    def speaking_duration(self, *, sentence: str) -> float:
        """
        :param sentence: The text to say.
        :return: Seconds from publishing *sentence* until it is expected to be spoken.
        """
        return self.speech_delay + self.seconds_per_word * len(sentence.split())

    def say(self, *, sentence: str) -> None:
        """
        Publish *sentence*, after waiting up to :attr:`speech_node_timeout` for the
        text-to-speech node to subscribe, so the first sentence is not lost; then keep
        the microphone muted for :meth:`speaking_duration`.
        """
        deadline = time.monotonic() + self.speech_node_timeout
        while (
            self.publisher.get_subscription_count() == 0 and time.monotonic() < deadline
        ):
            time.sleep(self.subscriber_check_interval)
        if self.publisher.get_subscription_count() == 0:
            self.node.get_logger().warning(
                f"Nobody listens on {self.topic}, so nobody says: {sentence}"
            )
        self.node.get_logger().info(f"Saying: {sentence}")
        with self.microphone.mute():
            self.publisher.publish(self.message(sentence=sentence))
            time.sleep(self.speaking_duration(sentence=sentence))


@dataclass(kw_only=True)
class TextTopicVoice(PublishingVoice):
    """
    Says sentences through a text-to-speech node that reads plain text on
    :attr:`TextToSpeechTopic.TEXT`, such as one on a laptop.
    """

    @property
    def topic(self) -> str:
        return TextToSpeechTopic.TEXT

    @property
    def message_type(self) -> type:
        return String

    def message(self, *, sentence: str) -> String:
        return String(data=sentence)


@dataclass(kw_only=True)
class RobotVoice(PublishingVoice):
    """
    Says sentences in English through the HSR's speech engine. Where the engine offers
    :attr:`RobotSpeechInterface.ACTION`, each sentence is spoken to its end with the
    microphone muted; otherwise it is published on :attr:`RobotSpeechInterface.TOPIC`
    as :meth:`PublishingVoice.say` does.
    """

    speech_action_timeout: float = 2.0
    """
    Seconds to wait for the speech engine's action before publishing on its topic
    instead.
    """

    executor: SingleThreadedExecutor = field(init=False)
    """
    Runs the action's callbacks while a sentence is spoken.
    """

    speech_action: ActionClient = field(init=False)
    """
    Asks the speech engine to speak a sentence to its end.
    """

    def __post_init__(self) -> None:
        """
        Load the speech engine's message types, then advertise its topic and connect to
        its action.

        :raises RobotVoiceMessagesUnavailable: When the robot's ROS workspace is not
            sourced.
        """
        message_package = RobotSpeechInterface.MESSAGE.split("/")[0]
        if importlib.util.find_spec(message_package) is None:
            raise RobotVoiceMessagesUnavailable(
                message_type=RobotSpeechInterface.MESSAGE
            )
        super().__post_init__()
        self.executor = SingleThreadedExecutor(context=self.node.context)
        self.executor.add_node(self.node)
        self.speech_action = ActionClient(
            self.node, self.action_type, RobotSpeechInterface.ACTION
        )

    @property
    def topic(self) -> str:
        return RobotSpeechInterface.TOPIC

    @cached_property
    def message_type(self) -> type:
        return get_message(RobotSpeechInterface.MESSAGE)

    @cached_property
    def action_type(self) -> type:
        """
        :return: The action class of :attr:`RobotSpeechInterface.ACTION`.
        """
        return get_action(RobotSpeechInterface.ACTION_TYPE)

    @cached_property
    def speaks_to_the_end(self) -> bool:
        """
        :return: Whether the speech engine offers :attr:`RobotSpeechInterface.ACTION`
            within :attr:`speech_action_timeout`.
        """
        offered = self.speech_action.wait_for_server(
            timeout_sec=self.speech_action_timeout
        )
        self.node.get_logger().info(
            f"Speaking through {RobotSpeechInterface.ACTION} with the microphone muted."
            if offered
            else f"No {RobotSpeechInterface.ACTION}; publishing on "
            f"{RobotSpeechInterface.TOPIC} with the microphone muted for the expected "
            f"speaking time."
        )
        return offered

    def message(self, *, sentence: str) -> Any:
        message = self.message_type()
        message.language = self.message_type.ENGLISH
        message.sentence = sentence
        return message

    def say(self, *, sentence: str) -> None:
        """
        Speak *sentence* to its end with the microphone muted where the speech engine
        offers its action, otherwise as :meth:`PublishingVoice.say` does.
        """
        if not self.speaks_to_the_end:
            super().say(sentence=sentence)
            return
        self.node.get_logger().info(f"Saying: {sentence}")
        with self.microphone.mute():
            sending = self.speech_action.send_goal_async(
                self.action_type.Goal(data=self.message(sentence=sentence))
            )
            self.executor.spin_until_future_complete(sending)
            goal = sending.result()
            if not goal.accepted:
                self.node.get_logger().warning(f"The speech engine refused: {sentence}")
                return
            self.executor.spin_until_future_complete(goal.get_result_async())


class VoiceKind(StrEnum):
    """
    Where the robot's sentences are spoken.
    """

    ROBOT = "robot"
    """
    By the HSR's speech engine, through :class:`RobotVoice`.
    """

    TEXT_TOPIC = "tts-text"
    """
    By a text-to-speech node reading plain text, through :class:`TextTopicVoice`.
    """

    LOUDSPEAKER = "loudspeaker"
    """
    On this computer's loudspeaker with Piper, through :class:`LoudspeakerVoice`.
    """


# %% Command line
class InteractionOption(StrEnum):
    """
    The options of ``human-robot-interaction``.
    """

    INTRODUCTION_MODEL = "--introduction-model"
    """
    Sets :attr:`HumanRobotInteractionCommandLine.introduction_model_path`.
    """

    VOICE = "--voice"
    """
    Sets :attr:`HumanRobotInteractionCommandLine.voice_kind`.
    """

    GUEST_COUNT = "--guest-count"
    """
    Sets :attr:`HumanRobotInteractionCommandLine.guest_count`.
    """

    DEVICE = "--device"
    """
    Sets :attr:`HumanRobotInteractionCommandLine.device`.
    """

    DEVICE_SAMPLE_RATE = "--device-sample-rate"
    """
    Sets :attr:`HumanRobotInteractionCommandLine.device_sample_rate`.
    """

    LIST_DEVICES = "--list-devices"
    """
    Prints the available input devices instead of welcoming guests.
    """

    MODEL_SIZE = "--model-size"
    """
    Sets :attr:`HumanRobotInteractionCommandLine.model_size`.
    """

    COMPUTE_TYPE = "--compute-type"
    """
    Sets :attr:`HumanRobotInteractionCommandLine.compute_type`.
    """

    LANGUAGE = "--language"
    """
    Sets :attr:`HumanRobotInteractionCommandLine.language`.
    """


@dataclass(kw_only=True)
class HumanRobotInteractionCommandLine:
    """
    The settings of a human-robot interaction started from the command line.
    """

    introduction_model_path: Path | None = None
    """
    The GGUF file of the instruct model that reads a guest's name and favourite drink,
    ``None`` to download :class:`DefaultIntroductionModel` into the Hugging Face cache.
    """

    voice_kind: VoiceKind = VoiceKind.ROBOT
    """
    Where the robot's sentences are spoken.
    """

    guest_count: int = HumanRobotInteraction.guest_count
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

    node_name: str = "human_robot_interaction"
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
            settings.human_robot_interaction(context=context).welcome_guests()

    @classmethod
    @called_positionally
    def stop(cls, signal_number: int, frame: FrameType | None) -> None:
        """
        Exit with the status shells give a process the signal ended, unwinding the
        interaction so it releases the microphone.

        :param signal_number: The signal that stops the interaction.
        :param frame: The frame the signal interrupted.
        """
        sys.exit(cls.signal_exit_status_base + signal_number)

    @classmethod
    def from_arguments(
        cls, *, arguments: list[str]
    ) -> HumanRobotInteractionCommandLine:
        """
        Read the settings, or print the input devices and exit when they were asked
        for, whatever else the command line holds.

        :param arguments: The command line after the program name.
        :return: The settings the options set, the defaults for the others.
        """
        device_listing = argparse.ArgumentParser(add_help=False)
        device_listing.add_argument(InteractionOption.LIST_DEVICES, action="store_true")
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
        :return: The parser of every option of ``human-robot-interaction``, its defaults those of
            this class.
        """
        defaults = cls()
        parser = argparse.ArgumentParser(
            description="Greet guests, learn each guest's name and favourite drink, "
            "and introduce them to the guests who came later."
        )
        parser.add_argument(
            InteractionOption.INTRODUCTION_MODEL,
            type=Path,
            default=defaults.introduction_model_path,
            help="GGUF file of an instruct model in the chat format of Qwen "
            f"(default: {DefaultIntroductionModel.FILE}, downloaded into the Hugging "
            "Face cache on first use)",
        )
        parser.add_argument(
            InteractionOption.VOICE,
            type=VoiceKind,
            choices=list(VoiceKind),
            default=defaults.voice_kind,
            help=f"{VoiceKind.ROBOT}: the HSR's speech engine on "
            f"{RobotSpeechInterface.TOPIC}; {VoiceKind.TEXT_TOPIC}: plain text on "
            f"{TextToSpeechTopic.TEXT}; {VoiceKind.LOUDSPEAKER}: Piper on this "
            f"computer (default: {defaults.voice_kind})",
        )
        parser.add_argument(
            InteractionOption.GUEST_COUNT,
            type=int,
            default=defaults.guest_count,
            help=f"how many guests to welcome (default: {defaults.guest_count})",
        )
        parser.add_argument(
            InteractionOption.DEVICE,
            default=defaults.device,
            help=f"index, or any unique part of the name, of the input device "
            f"{InteractionOption.LIST_DEVICES} shows (default: the system's input)",
        )
        parser.add_argument(
            InteractionOption.DEVICE_SAMPLE_RATE,
            type=int,
            default=defaults.device_sample_rate,
            help="samples per second the input device records at, for devices that "
            "cannot record at 16000 Hz, such as 48000",
        )
        parser.add_argument(
            InteractionOption.LIST_DEVICES,
            action="store_true",
            help="print the input devices, the default one starred, and exit",
        )
        parser.add_argument(
            InteractionOption.MODEL_SIZE,
            type=WhisperModelSize,
            choices=list(WhisperModelSize),
            default=defaults.model_size,
            help=f"Whisper model (default: {defaults.model_size})",
        )
        parser.add_argument(
            InteractionOption.COMPUTE_TYPE,
            type=WhisperComputeType,
            choices=list(WhisperComputeType),
            default=defaults.compute_type,
            help=f"number format of the model (default: {defaults.compute_type})",
        )
        parser.add_argument(
            InteractionOption.LANGUAGE,
            type=WhisperLanguage,
            choices=list(WhisperLanguage),
            default=defaults.language,
            help=f"language of the speech (default: {defaults.language})",
        )
        return parser

    def human_robot_interaction(self, *, context: Context) -> HumanRobotInteraction:
        """
        :param context: The initialized ROS context the node joins.
        :return: An interaction with these settings, not greeting yet.
        """
        introduction_model = (
            IntroductionModel.from_hugging_face()
            if self.introduction_model_path is None
            else IntroductionModel(model_path=self.introduction_model_path)
        )
        microphone = Microphone(
            device=self.device, device_sample_rate=self.device_sample_rate
        )
        recognizer = SpeechRecognizer(
            microphone=microphone,
            transcriber=WhisperTranscriber(
                model_size=self.model_size,
                language=self.language,
                compute_type=self.compute_type,
            ),
        )
        return HumanRobotInteraction(
            conversation=Conversation(
                voice=self.voice(context=context, microphone=microphone),
                recognizer=recognizer,
            ),
            introduction_model=introduction_model,
            guest_count=self.guest_count,
        )

    def voice(self, *, context: Context, microphone: Microphone) -> Voice:
        """
        :param context: The initialized ROS context a voice's node joins.
        :param microphone: The microphone a voice mutes while it speaks.
        :return: The voice of :attr:`voice_kind`.
        :raises RobotVoiceMessagesUnavailable: When the robot's voice is chosen but the
            robot's ROS workspace is not sourced.
        """
        if self.voice_kind is VoiceKind.LOUDSPEAKER:
            return LoudspeakerVoice(microphone=microphone)
        node = rclpy.create_node(self.node_name, context=context)
        if self.voice_kind is VoiceKind.TEXT_TOPIC:
            return TextTopicVoice(node=node, microphone=microphone)
        return RobotVoice(node=node, microphone=microphone)
