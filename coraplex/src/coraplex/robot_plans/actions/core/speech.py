"""
Actions that let the robot say sentences out loud.
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass, field

from rclpy.action import ActionClient
from rclpy.task import Future
from rosidl_runtime_py.utilities import get_action

from coraplex.robot_plans.actions.base import SequentialAction
from coraplex.ticked_node import CoraplexTickedNode
from cramph.context import ContextExtension
from cramph.data_types import ObservationStateValue
from cramph.node import StatechartNode, SucceedsOnObservingTrue
from giskardpy.motion_statechart.ros_context import RosContextExtension
from krrood.patterns.called_positionally import called_positionally
from krrood.patterns.classproperty import classproperty
from semantic_digital_twin.robots.speech_engine import SpeechEngine

logger = logging.getLogger(__name__)

# %% saying a sentence inside the statechart


@dataclass(eq=False, repr=False, kw_only=True)
class LogSentence(CoraplexTickedNode, SucceedsOnObservingTrue):
    """
    Statechart node that writes a sentence to the log when it starts and then succeeds,
    for a robot that cannot say it out loud.
    """

    sentence: str
    """
    The English sentence to say.
    """

    def on_start(self) -> None:
        """
        Writes :attr:`sentence` to the log, see :meth:`StatechartNode.on_start`.
        """
        logger.info(f"Saying: {self.sentence}")

    def on_tick(self) -> ObservationStateValue:
        """
        :return: True, since the sentence was said when the node started.
        """
        return ObservationStateValue.TRUE


@dataclass(eq=False, repr=False, kw_only=True)
class SaySentence(CoraplexTickedNode, SucceedsOnObservingTrue):
    """
    Statechart node that has a robot's speech engine say a sentence and succeeds once
    the sentence is said.

    No tick waits for the speech engine, so the steps running alongside the node keep
    moving while it speaks. A sentence no speech engine takes within
    :attr:`server_timeout` is left unsaid with a warning, and the node succeeds.
    """

    sentence: str
    """
    The English sentence to say.
    """

    speech_engine: type[SpeechEngine]
    """
    The speech engine that says the sentence.
    """

    server_timeout: float = 2.0
    """
    How long the node waits for :attr:`speech_engine` to be found, and then for it to
    take the sentence, in seconds.
    """

    _client: ActionClient | None = field(init=False, default=None, repr=False)
    """
    The client of the action of :attr:`speech_engine`, created during :meth:`set_up`.
    """

    _is_saying: bool = field(init=False, default=False, repr=False)
    """
    Whether the node waits for :attr:`speech_engine` to take or to say :attr:`sentence`.
    """

    _is_taken: bool = field(init=False, default=False, repr=False)
    """
    Whether :attr:`speech_engine` took :attr:`sentence`.
    """

    _sent_at: float = field(init=False, default=0.0, repr=False)
    """
    When :attr:`sentence` was sent, in seconds of :func:`time.monotonic`.
    """

    @classproperty
    def required_context_extensions(cls) -> tuple[type[ContextExtension], ...]:
        """
        Adds :class:`RosContextExtension`, which reaches the speech engine, to
        :attr:`StatechartNode.required_context_extensions`.
        """
        return super().required_context_extensions + (RosContextExtension,)

    def set_up(self) -> None:
        """
        Creates :attr:`_client` and waits for :attr:`speech_engine` in addition to
        :meth:`StatechartNode.set_up`, so the sentence is only sent to a speech engine
        that was found.
        """
        super().set_up()
        self._client = self.context.require_extension(
            extension_type=RosContextExtension
        ).get_or_create_action_client(
            message_type=get_action(self.speech_engine.action_type),
            action_topic=self.speech_engine.action_name,
        )
        if not self._client.wait_for_server(timeout_sec=self.server_timeout):
            logger.warning(
                f"No speech engine serves {self.speech_engine.action_name} yet."
            )

    def on_start(self) -> None:
        """
        Sends :attr:`sentence` to :attr:`speech_engine`, see
        :meth:`StatechartNode.on_start`.
        """
        if not self._client.server_is_ready():
            logger.warning(
                f"No speech engine serves {self.speech_engine.action_name}; "
                f"left unsaid: {self.sentence}"
            )
            return
        self._is_saying = True
        self._is_taken = False
        self._sent_at = time.monotonic()
        goal = self.speech_engine.create_goal(
            goal_class=get_action(self.speech_engine.action_type).Goal,
            sentence=self.sentence,
        )
        self._client.send_goal_async(goal).add_done_callback(self.wait_for_the_sentence)

    @called_positionally
    def wait_for_the_sentence(self, goal_response: Future) -> None:
        """
        :param goal_response: The answer of :attr:`speech_engine` to the sentence.
        """
        goal_handle = goal_response.result()
        if not goal_handle.accepted:
            logger.warning(f"The speech engine refused: {self.sentence}")
            self._is_saying = False
            return
        self._is_taken = True
        goal_handle.get_result_async().add_done_callback(self.end_the_sentence)

    @called_positionally
    def end_the_sentence(self, result: Future) -> None:
        """
        :param result: The result of :attr:`speech_engine` once the sentence is said.
        """
        self._is_saying = False

    def on_tick(self) -> ObservationStateValue:
        """
        :return: True once the sentence is said or left unsaid, unknown while it is
            said.
        """
        if not self._is_saying:
            return ObservationStateValue.TRUE
        if (
            not self._is_taken
            and time.monotonic() - self._sent_at > self.server_timeout
        ):
            logger.warning(f"The speech engine did not take: {self.sentence}")
            self._is_saying = False
            return ObservationStateValue.TRUE
        return ObservationStateValue.UNKNOWN


# %% talking


@dataclass(eq=False, repr=False, kw_only=True)
class TalkAction(SequentialAction):
    """
    Lets the robot say a sentence.
    """

    sentence: str
    """
    The English sentence to say.
    """

    speech_engine: type[SpeechEngine] | None = field(default=None, init=False)
    """
    The speech engine that says the sentence, as set by the plan transformations
    configuring the action.

    None writes the sentence to the log instead.
    """

    def create_steps(self) -> list[StatechartNode]:
        if self.speech_engine is None:
            return [LogSentence(sentence=self.sentence)]
        return [SaySentence(sentence=self.sentence, speech_engine=self.speech_engine)]
