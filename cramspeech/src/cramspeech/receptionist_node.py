"""
The ``receptionist`` command, with which the robot welcomes guests, speaking through the
robot's text-to-speech node. This module needs a sourced ROS installation.
"""

from __future__ import annotations

import sys
import time
from dataclasses import dataclass, field
from enum import StrEnum
from pathlib import Path

import rclpy
from krrood.patterns.classproperty import classproperty
from rclpy.context import Context
from rclpy.node import Node
from rclpy.publisher import Publisher
from std_msgs.msg import String

from cramspeech.conversation import Conversation, Voice
from cramspeech.inference.introduction_model import IntroductionModel
from cramspeech.receptionist import Receptionist
from cramspeech.speech_node import SpeechCommandLine, SpeechTopic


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


# %% Command line
class ReceptionistOption(StrEnum):
    """
    The options of ``receptionist`` besides those of :class:`SpeechCommandLine`.
    """

    INTRODUCTION_MODEL = "--introduction-model"
    """
    Sets :attr:`ReceptionistCommandLine.introduction_model_path`.
    """

    GUEST_COUNT = "--guest-count"
    """
    Sets :attr:`ReceptionistCommandLine.guest_count`.
    """


@dataclass(kw_only=True)
class ReceptionistCommandLine(SpeechCommandLine):
    """
    The settings of a receptionist started from the command line.
    """

    introduction_model_path: Path
    """
    The GGUF file of the instruct model that reads a guest's name and favourite drink.
    """

    guest_count: int = Receptionist.guest_count
    """
    How many guests the robot welcomes before it stops.
    """

    node_name: str = "receptionist"
    """
    Name of the ROS node that publishes what the robot says.
    """

    @classmethod
    def run(cls) -> None:
        """
        Read the settings from the command line and welcome the guests, until all are
        welcomed or the process is stopped by Ctrl+C or SIGTERM.
        """
        settings = cls.from_arguments(arguments=sys.argv[1:])
        cls.stop_on_signals()
        with Context() as context:
            settings.receptionist(context=context).welcome_guests()

    @classmethod
    def from_arguments(cls, *, arguments: list[str]) -> ReceptionistCommandLine:
        """
        :param arguments: The command line after the program name.
        :return: The settings the options set, the defaults for the others.
        """
        parser = cls.argument_parser(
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
            ReceptionistOption.GUEST_COUNT,
            type=int,
            default=Receptionist.guest_count,
            help=f"how many guests to welcome (default: {Receptionist.guest_count})",
        )
        options = cls.parse_arguments(parser=parser, arguments=arguments)
        return cls.from_options(
            options=options,
            introduction_model_path=options.introduction_model,
            guest_count=options.guest_count,
        )

    def receptionist(self, *, context: Context) -> Receptionist:
        """
        :param context: The initialized ROS context the node joins.
        :return: A receptionist with these settings on a new ROS node, not greeting
            yet.
        """
        node = rclpy.create_node(self.node_name, context=context)
        return Receptionist(
            conversation=Conversation(
                voice=TopicVoice(node=node), recognizer=self.recognizer()
            ),
            introduction_model=IntroductionModel(
                model_path=self.introduction_model_path
            ),
            guest_count=self.guest_count,
        )
