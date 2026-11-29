"""
Actions that let the robot say sentences out loud.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass, field

from rclpy.publisher import Publisher
from rosidl_runtime_py.utilities import get_message

from coraplex.robot_plans.actions.base import SequentialAction
from cramph.data_types import ObservationStateValue
from cramph.node import StatechartNode, SucceedsOnObservingTrue
from giskardpy.motion_statechart.ros_context import RosContextExtension
from semantic_digital_twin.robots.speech_engine import SpeechEngine

logger = logging.getLogger(__name__)

# %% saying a sentence inside the statechart


@dataclass(eq=False, repr=False, kw_only=True)
class LogSentence(SucceedsOnObservingTrue, StatechartNode):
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
class PublishSentence(SucceedsOnObservingTrue, StatechartNode):
    """
    Statechart node that hands a sentence to a robot's speech engine when it starts and
    then succeeds.

    .. note:: The node succeeds once the sentence is handed over, while the robot may
        still be saying it.
    """

    sentence: str
    """
    The English sentence to say.
    """

    speech_engine: type[SpeechEngine]
    """
    The speech engine that says the sentence.
    """

    message_queue_depth: int = 10
    """
    Number of sentences the publisher keeps for a speech engine that falls behind.
    """

    _publisher: Publisher | None = field(init=False, default=None, repr=False)
    """
    The publisher to :attr:`speech_engine`, created during :meth:`set_up`.
    """

    def set_up(self) -> None:
        """
        Creates :attr:`_publisher` in addition to :meth:`StatechartNode.set_up`.
        """
        super().set_up()
        ros_node = self.context.require_extension(
            extension_type=RosContextExtension
        ).ros_node
        self._publisher = ros_node.create_publisher(
            get_message(self.speech_engine.message_type),
            self.speech_engine.topic,
            self.message_queue_depth,
        )

    def on_start(self) -> None:
        """
        Publishes :attr:`sentence` to :attr:`speech_engine`, see
        :meth:`StatechartNode.on_start`.
        """
        self._publisher.publish(
            self.speech_engine.create_message(
                message_class=self._publisher.msg_type, sentence=self.sentence
            )
        )

    def on_tick(self) -> ObservationStateValue:
        """
        :return: True, since the sentence was handed over when the node started.
        """
        return ObservationStateValue.TRUE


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
        return [
            PublishSentence(sentence=self.sentence, speech_engine=self.speech_engine)
        ]
