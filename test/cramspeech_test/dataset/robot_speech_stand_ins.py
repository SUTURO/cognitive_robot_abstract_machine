"""
Stand-ins for the HSR's speech engine and its message types, so the robot's voice can be
tested without the robot's ROS workspace.
"""

from __future__ import annotations

# %% Imports
import logging
from dataclasses import dataclass, field

from cramspeech.microphone import Microphone
from krrood.patterns.called_positionally import called_positionally
from rclpy.event_handler import PublisherEventCallbacks
from rclpy.task import Future
from typing_extensions import Any

from .conversation_stand_ins import is_muted


# %% Message types
@dataclass(kw_only=True)
class VoiceMessage:
    """
    Takes the place of ``tmc_voice_msgs/msg/Voice``.
    """

    language: int = 0
    """
    The language the sentence is in, :attr:`ENGLISH` for English.
    """

    sentence: str = ""
    """
    The text to say.
    """

    ENGLISH = 1
    """
    The value of :attr:`language` for English, as the real message defines it.
    """


@dataclass(kw_only=True)
class TalkRequestGoal:
    """
    Takes the place of the goal of ``tmc_voice_msgs/action/TalkRequest``.
    """

    data: VoiceMessage
    """
    The sentence to speak.
    """


class TalkRequestAction:
    """
    Takes the place of ``tmc_voice_msgs/action/TalkRequest``.
    """

    Goal = TalkRequestGoal
    """
    The goal class of the action.
    """


# %% Speech engine
@dataclass(kw_only=True)
class SpeechEngine:
    """
    The HSR's speech engine: keeps every sentence sent to its action and published on
    its topic, and notes whether the microphone was muted while it spoke.
    """

    microphone: Microphone
    """
    The microphone whose mute is noted.
    """

    offers_action: bool = True
    """
    Whether the engine offers its action, or only its topic.
    """

    spoken_through_action: list[VoiceMessage] = field(default_factory=list)
    """
    Every sentence sent to the action, in order.
    """

    published: list[VoiceMessage] = field(default_factory=list)
    """
    Every sentence published on the topic, in order.
    """

    muted_while_speaking: list[bool] = field(default_factory=list)
    """
    Per sentence sent to the action, whether the microphone was muted.
    """

    def action_client(self, *_: Any, **__: Any) -> SpeechActionClient:
        """
        :return: A client of this engine's action, in place of
            :class:`rclpy.action.ActionClient`.
        """
        return SpeechActionClient(engine=self)

    def node(self) -> NodeOfTheSpeechEngine:
        """
        :return: A node whose publishers publish to this engine's topic.
        """
        return NodeOfTheSpeechEngine(engine=self)


@dataclass(kw_only=True)
class SpeechActionClient:
    """
    Takes the place of :class:`rclpy.action.ActionClient` for the speech engine's action.
    """

    engine: SpeechEngine
    """
    The engine the goals go to.
    """

    def wait_for_server(self, *, timeout_sec: float) -> bool:
        """
        :return: Whether the engine offers its action.
        """
        return self.engine.offers_action

    @called_positionally
    def send_goal_async(self, goal: TalkRequestGoal) -> Future:
        """
        Speak the goal's sentence at once.

        :return: A completed future of an accepted goal.
        """
        self.engine.muted_while_speaking.append(is_muted(self.engine.microphone))
        self.engine.spoken_through_action.append(goal.data)
        sending = Future()
        sending.set_result(AcceptedGoal())
        return sending


@dataclass(kw_only=True)
class AcceptedGoal:
    """
    Takes the place of an accepted :class:`rclpy.action.client.ClientGoalHandle`.
    """

    accepted: bool = True
    """
    Whether the speech engine accepted the goal.
    """

    def get_result_async(self) -> Future:
        """
        :return: A completed future, since the sentence was spoken at once.
        """
        result = Future()
        result.set_result(None)
        return result


@dataclass(kw_only=True)
class NodeOfTheSpeechEngine:
    """
    Takes the place of a :class:`rclpy.node.Node` whose publishers reach the speech
    engine's topic.
    """

    engine: SpeechEngine
    """
    The engine whose topic is published on.
    """

    context: None = None
    """
    No ROS context, since nothing reaches ROS.
    """

    def create_publisher(
        self, *_: Any, event_callbacks: PublisherEventCallbacks
    ) -> PublisherToTheSpeechEngine:
        """
        Tell *event_callbacks* at once that the speech engine subscribed.

        :return: A publisher to the engine's topic.
        """
        event_callbacks.matched(SubscribersMatched(current_count=1))
        return PublisherToTheSpeechEngine(engine=self.engine)

    def get_logger(self) -> logging.Logger:
        """
        :return: A standard logger in place of the node's.
        """
        return logging.getLogger(__name__)


@dataclass(kw_only=True)
class SubscribersMatched:
    """
    Takes the place of the matched status a publisher's event callback receives.
    """

    current_count: int
    """
    The number of subscribers currently matched.
    """


@dataclass(kw_only=True)
class PublisherToTheSpeechEngine:
    """
    Takes the place of a :class:`rclpy.publisher.Publisher` to the speech engine's topic.
    """

    engine: SpeechEngine
    """
    The engine that keeps what is published.
    """

    @called_positionally
    def publish(self, message: VoiceMessage) -> None:
        """
        Keep *message* as published.
        """
        self.engine.published.append(message)


@dataclass(kw_only=True)
class ExecutorDoingNothing:
    """
    Takes the place of :class:`rclpy.executors.SingleThreadedExecutor`, since every
    future of the stand-ins is complete at once.
    """

    context: Any = None
    """
    The context the executor would run in.
    """

    @called_positionally
    def add_node(self, node: Any) -> None:
        """
        Ignore *node*.
        """

    @called_positionally
    def spin_until_future_complete(
        self, future: Future, *, timeout_sec: float | None = None
    ) -> None:
        """
        Return at once.
        """


# %% Waiting
@dataclass(kw_only=True)
class SleepNotingMutes:
    """
    Takes the place of :func:`time.sleep`: returns at once and notes every wait made
    while a microphone was muted.
    """

    microphone: Microphone
    """
    The microphone whose mute is noted.
    """

    muted_waits: list[float] = field(default_factory=list)
    """
    The seconds of every wait made while :attr:`microphone` was muted, in order.
    """

    @called_positionally
    def sleep(self, seconds: float) -> None:
        """
        Note *seconds* if :attr:`microphone` is muted, instead of waiting.
        """
        if is_muted(self.microphone):
            self.muted_waits.append(seconds)
