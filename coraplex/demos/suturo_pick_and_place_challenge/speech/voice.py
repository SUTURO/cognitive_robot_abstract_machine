"""
How the robot says a sentence between two parts of its plan: through the speech engine
of the real HSR, on the speaker of this computer, or only into the log. Importing this
module does not need the robot's ROS workspace.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import StrEnum
from importlib.util import find_spec

from rclpy.action import ActionClient
from robokudo.annotators.detected_objects_announcer import RobotVoiceInput
from robokudo.annotators.exceptions import RobotVoiceMessagesUnavailable
from rosidl_runtime_py.utilities import get_action, get_message
from typing_extensions import TYPE_CHECKING

from speech.exceptions import SpeechSynthesizerMissing
from speech.speech_synthesizer import SpeechSynthesizer

if TYPE_CHECKING:
    from rclpy.node import Node

# %% the speech engine of the robot


class RobotVoiceAction(StrEnum):
    """
    The action of the HSR's speech engine that says a sentence and finishes once the
    sentence is said.
    """

    SERVER = "/talk_request_action"
    """
    The name the speech engine serves the action under.
    """

    INTERFACE = "tmc_voice_msgs/action/TalkRequest"
    """
    The action's interface, provided by the robot's ROS workspace.
    """


# %% saying a sentence


class Voice(ABC):
    """
    How the robot says a sentence.
    """

    @abstractmethod
    def say(self, *, sentence: str) -> None:
        """
        :param sentence: What the robot says, in English.
        """


@dataclass(kw_only=True)
class LoggingVoice(Voice):
    """
    Says a sentence only by logging it.
    """

    ros_node: Node
    """
    The node whose logger writes the sentences.
    """

    def say(self, *, sentence: str) -> None:
        self.ros_node.get_logger().info(sentence)


@dataclass(kw_only=True)
class LocalSpeakerVoice(LoggingVoice):
    """
    Says a sentence on the speaker of this computer, for a simulated robot, and logs it.

    On a computer without a speech synthesizer it only logs.
    """

    synthesizer: SpeechSynthesizer = field(default_factory=SpeechSynthesizer)
    """
    Says the sentences out loud.
    """

    def __post_init__(self) -> None:
        """
        Warns once if the sentences will not be heard.
        """
        if not self.synthesizer.is_installed:
            self.ros_node.get_logger().warning(
                str(SpeechSynthesizerMissing(program=self.synthesizer.program))
            )

    def say(self, *, sentence: str) -> None:
        """
        Does what :meth:`LoggingVoice.say` does, and says ``sentence`` out loud,
        returning once it is said.
        """
        super().say(sentence=sentence)
        if not self.synthesizer.is_installed:
            return
        if not self.synthesizer.say(sentence=sentence):
            self.ros_node.get_logger().warning("The last sentence was not heard.")


@dataclass(kw_only=True)
class RobotVoice(LoggingVoice):
    """
    Says a sentence through the speech engine of the real HSR, and logs it.
    """

    voice_connection_timeout: float = 2.0
    """
    How long the robot waits for its speech engine to listen before it leaves a sentence
    unsaid, in seconds.
    """

    talk_request_client: ActionClient = field(init=False)
    """
    The client that hands the sentences to the robot's speech engine.
    """

    def __post_init__(self) -> None:
        """
        :raises RobotVoiceMessagesUnavailable: If the robot's ROS workspace is not
            sourced.
        """
        if find_spec(RobotVoiceInput.MESSAGE.split("/")[0]) is None:
            raise RobotVoiceMessagesUnavailable(message_type=RobotVoiceInput.MESSAGE)
        self.talk_request_client = ActionClient(
            self.ros_node,
            get_action(RobotVoiceAction.INTERFACE),
            RobotVoiceAction.SERVER,
        )

    def say(self, *, sentence: str) -> None:
        """
        Does what :meth:`LoggingVoice.say` does, and has the robot say ``sentence``,
        returning once the sentence is said.
        """
        super().say(sentence=sentence)
        if not self.talk_request_client.wait_for_server(
            timeout_sec=self.voice_connection_timeout
        ):
            self.ros_node.get_logger().warning(
                f"No speech engine serves {RobotVoiceAction.SERVER}; left unsaid."
            )
            return
        voice_message_type = get_message(RobotVoiceInput.MESSAGE)
        # The speech engine cuts off the sentence it says as soon as the next arrives.
        self.talk_request_client.send_goal(
            get_action(RobotVoiceAction.INTERFACE).Goal(
                data=voice_message_type(
                    language=voice_message_type.ENGLISH, sentence=sentence
                )
            )
        )
