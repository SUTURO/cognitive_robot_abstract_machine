"""
The ``nlp-listen`` command, which publishes heard speech on ROS topics. This module
needs a sourced ROS installation.
"""

from __future__ import annotations

import argparse
import signal
import sys
from dataclasses import dataclass, field
from enum import StrEnum
from types import FrameType

import rclpy
from krrood.patterns.called_positionally import called_positionally
from krrood.patterns.classproperty import classproperty
from rclpy.context import Context
from rclpy.node import Node
from rclpy.publisher import Publisher
from std_msgs.msg import String
from typing_extensions import Any, Self

from cramspeech.microphone import InputDevice, Microphone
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
    The ROS topics heard sentences are published on.
    """

    HEARD_TEXT = "whisper_out"
    """
    The text of each utterance, for anyone who acts on what was said.
    """

    TEXT_TO_SAY = "/tts_text"
    """
    Sentences the robot's text-to-speech node says out loud.
    """


# %% Publishing
@dataclass
class TranscriptPublisher:
    """
    Publishes the text of every utterance the microphone hears on
    :attr:`SpeechTopic.HEARD_TEXT`, and also on :attr:`SpeechTopic.TEXT_TO_SAY` when
    echoing.
    """

    node: Node
    """
    The ROS node the publishers belong to.
    """

    recognizer: SpeechRecognizer
    """
    Hears the utterances and transcribes them.
    """

    message_queue_depth: int = 10
    """
    Number of messages each publisher keeps for subscribers that fall behind.
    """

    echo_heard_speech: bool = False
    """
    Whether the robot's text-to-speech node also receives what was heard, and so says
    it back.
    """

    publishers: dict[SpeechTopic, Publisher] = field(init=False)
    """
    One publisher per topic the heard text goes to.
    """

    def __post_init__(self) -> None:
        topics = [SpeechTopic.HEARD_TEXT]
        if self.echo_heard_speech:
            topics.append(SpeechTopic.TEXT_TO_SAY)
        self.publishers = {
            topic: self.node.create_publisher(String, topic, self.message_queue_depth)
            for topic in topics
        }

    def publish_heard_speech(self) -> None:
        """
        Listen from now on and publish the text of every utterance in which words were
        heard.

        :raises MicrophoneStopped: When the microphone stops delivering audio.
        """
        logger = self.node.get_logger()
        logger.info("Listening.")
        for transcript in self.recognizer.hear_utterances():
            if not transcript.text:
                continue
            logger.info(f"Heard: {transcript.text}")
            for publisher in self.publishers.values():
                publisher.publish(String(data=transcript.text))


# %% Command line
class CommandLineOption(StrEnum):
    """
    The options of ``nlp-listen``.
    """

    DEVICE = "--device"
    """
    Sets :attr:`SpeechCommandLine.device`.
    """

    MODEL_SIZE = "--model-size"
    """
    Sets :attr:`SpeechCommandLine.model_size`.
    """

    COMPUTE_TYPE = "--compute-type"
    """
    Sets :attr:`SpeechCommandLine.compute_type`.
    """

    LIST_DEVICES = "--list-devices"
    """
    Prints the available input devices instead of listening.
    """

    LANGUAGE = "--language"
    """
    Sets :attr:`SpeechCommandLine.language`.
    """

    ECHO = "--echo"
    """
    Sets :attr:`ListenCommandLine.echo_heard_speech`.
    """


@dataclass(kw_only=True)
class SpeechCommandLine:
    """
    The settings every speech command started from the command line shares: which
    microphone it listens to and how Whisper transcribes it.
    """

    device: int | str | None = None
    """
    Index or name of the input device as ``python -m sounddevice`` lists it, ``None``
    for the system's default input.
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

    @classproperty
    def signal_exit_status_base(cls) -> int:
        """
        :return: The number shells add to a signal's number to report a process that
            the signal ended.
        """
        return 128

    @classmethod
    def stop_on_signals(cls) -> None:
        """
        Make Ctrl+C and SIGTERM end the command through :meth:`stop`.
        """
        for stop_signal in (signal.SIGINT, signal.SIGTERM):
            signal.signal(stop_signal, cls.stop)

    @classmethod
    @called_positionally
    def stop(cls, signal_number: int, frame: FrameType | None) -> None:
        """
        Exit with the status shells give a process the signal ended, unwinding the
        command so it releases the microphone.

        :param signal_number: The signal that stops the command.
        :param frame: The frame the signal interrupted.
        """
        sys.exit(cls.signal_exit_status_base + signal_number)

    @classmethod
    def argument_parser(cls, *, description: str) -> argparse.ArgumentParser:
        """
        :param description: What the command does, for its help.
        :return: A parser that knows the options of the shared settings and
            :attr:`CommandLineOption.LIST_DEVICES`.
        """
        defaults = SpeechCommandLine()
        parser = argparse.ArgumentParser(description=description)
        parser.add_argument(
            CommandLineOption.DEVICE,
            default=defaults.device,
            help=f"index, or any unique part of the name, of the input device "
            f"{CommandLineOption.LIST_DEVICES} shows (default: the system's input)",
        )
        parser.add_argument(
            CommandLineOption.LIST_DEVICES,
            action="store_true",
            help="print the input devices, the default one starred, and exit",
        )
        parser.add_argument(
            CommandLineOption.MODEL_SIZE,
            type=WhisperModelSize,
            choices=list(WhisperModelSize),
            default=defaults.model_size,
            help=f"Whisper model (default: {defaults.model_size})",
        )
        parser.add_argument(
            CommandLineOption.COMPUTE_TYPE,
            type=WhisperComputeType,
            choices=list(WhisperComputeType),
            default=defaults.compute_type,
            help=f"number format of the model (default: {defaults.compute_type})",
        )
        parser.add_argument(
            CommandLineOption.LANGUAGE,
            type=WhisperLanguage,
            choices=list(WhisperLanguage),
            default=defaults.language,
            help=f"language of the speech (default: {defaults.language})",
        )
        return parser

    @classmethod
    def parse_arguments(
        cls, *, parser: argparse.ArgumentParser, arguments: list[str]
    ) -> argparse.Namespace:
        """
        Parse the command line, or print the input devices and exit when they were asked
        for, whatever other options the command requires.

        :param parser: A parser from :meth:`argument_parser`, with the command's own
            options added.
        :param arguments: The command line after the program name.
        :return: The parsed options.
        """
        device_listing = argparse.ArgumentParser(add_help=False)
        device_listing.add_argument(CommandLineOption.LIST_DEVICES, action="store_true")
        listing_options, _ = device_listing.parse_known_args(arguments)
        if listing_options.list_devices:
            print("\n".join(str(device) for device in InputDevice.list_available()))
            parser.exit()
        return parser.parse_args(arguments)

    @classmethod
    def from_options(cls, *, options: argparse.Namespace, **settings: Any) -> Self:
        """
        :param options: Options parsed by :meth:`parse_arguments`.
        :param settings: The settings of the command's own options.
        :return: The command's settings, with a device index read as a number.
        """
        device = options.device
        return cls(
            device=int(device) if device is not None and device.isdigit() else device,
            model_size=options.model_size,
            compute_type=options.compute_type,
            language=options.language,
            **settings,
        )

    def recognizer(self) -> SpeechRecognizer:
        """
        :return: A recognizer that hears the microphone and transcribes as these
            settings say.
        """
        return SpeechRecognizer(
            microphone=Microphone(device=self.device),
            transcriber=WhisperTranscriber(
                model_size=self.model_size,
                language=self.language,
                compute_type=self.compute_type,
            ),
        )


@dataclass(kw_only=True)
class ListenCommandLine(SpeechCommandLine):
    """
    The settings of a speech listener started from the command line.
    """

    node_name: str = "nlp_listener"
    """
    Name of the ROS node that publishes the heard text.
    """

    echo_heard_speech: bool = False
    """
    Whether the robot's text-to-speech node also receives what was heard, and so says
    it back.
    """

    @classmethod
    def run(cls) -> None:
        """
        Read the settings from the command line and publish what is heard until the
        microphone stops or the process is stopped by Ctrl+C or SIGTERM.

        Stopping releases the microphone and shuts down ROS.
        """
        settings = cls.from_arguments(sys.argv[1:])
        cls.stop_on_signals()
        with Context() as context:
            settings.publisher(context).publish_heard_speech()

    @classmethod
    def from_arguments(cls, arguments: list[str]) -> ListenCommandLine:
        """
        :param arguments: The command line after the program name.
        :return: The settings the options set, the defaults for the others.
        """
        parser = cls.argument_parser(
            description=f"Listen to a microphone and publish every heard sentence on "
            f"{SpeechTopic.HEARD_TEXT}."
        )
        parser.add_argument(
            CommandLineOption.ECHO,
            action="store_true",
            default=cls().echo_heard_speech,
            help=f"also publish every heard sentence on {SpeechTopic.TEXT_TO_SAY}, so "
            f"the robot says it back",
        )
        options = cls.parse_arguments(parser=parser, arguments=arguments)
        return cls.from_options(options=options, echo_heard_speech=options.echo)

    def publisher(self, context: Context) -> TranscriptPublisher:
        """
        :param context: The initialized ROS context the node joins.
        :return: A publisher with these settings on a new ROS node, not listening yet.
        """
        return TranscriptPublisher(
            node=rclpy.create_node(self.node_name, context=context),
            recognizer=self.recognizer(),
            echo_heard_speech=self.echo_heard_speech,
        )
