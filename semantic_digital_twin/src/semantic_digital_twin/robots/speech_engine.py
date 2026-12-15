"""
The speech engines robots say sentences out loud with, and the mixin of the robots that
have one.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

from krrood.patterns.classproperty import classproperty
from typing_extensions import Any

from semantic_digital_twin.robots.robot_part_mixins import RobotPartMixin

# %% speech engines


@dataclass(eq=False, kw_only=True)
class SpeechEngine(ABC):
    """
    A speech engine running on a robot that says the sentences published to it on a ROS
    topic, or sent to it as goals of a ROS action that finishes once the sentence is
    said.
    """

    @classproperty
    @abstractmethod
    def topic(cls) -> str:
        """
        The topic the speech engine reads the sentences to say from.
        """

    @classproperty
    @abstractmethod
    def message_type(cls) -> str:
        """
        The ROS message type of the sentences, such as ``std_msgs/msg/String``.
        """

    @classmethod
    @abstractmethod
    def create_message(cls, *, message_class: type, sentence: str) -> Any:
        """
        :param message_class: The class of :attr:`message_type`.
        :param sentence: The English sentence to say.
        :return: The message that has the speech engine say `sentence`.
        """

    @classproperty
    @abstractmethod
    def action_name(cls) -> str:
        """
        The name the speech engine serves its action under.
        """

    @classproperty
    @abstractmethod
    def action_type(cls) -> str:
        """
        The ROS action type, such as ``example_interfaces/action/Fibonacci``.
        """

    @classmethod
    @abstractmethod
    def create_goal(cls, *, goal_class: type, sentence: str) -> Any:
        """
        :param goal_class: The goal class of :attr:`action_type`.
        :param sentence: The English sentence to say.
        :return: The goal that has the speech engine say `sentence`.
        """


# %% robots with a speech engine


@dataclass(eq=False, kw_only=True)
class HasSpeechEngine(RobotPartMixin, ABC):
    """
    Mixin for robots that can say sentences out loud.
    """

    @classproperty
    @abstractmethod
    def speech_engine(cls) -> type[SpeechEngine]:
        """
        The speech engine running on the real robot.
        """
