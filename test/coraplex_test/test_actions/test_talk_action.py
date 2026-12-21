"""
Tests of the action that lets the robot say a sentence.
"""

from __future__ import annotations

# %% imports
import logging
import threading
import time
from dataclasses import dataclass, field

import pytest
import rclpy
from example_interfaces.action import Fibonacci
from krrood.adapters.json_serializer import from_json, to_json
from krrood.patterns.called_positionally import called_positionally
from krrood.patterns.classproperty import classproperty
from rclpy.action import ActionServer, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from typing_extensions import Any

import coraplex.robot_plans.actions.core.speech
from coraplex.robot_plans.actions.core.speech import (
    LogSentence,
    SaySentence,
    TalkAction,
)
from cramph.context import StatechartContext
from cramph.data_types import ObservationStateValue
from cramph.statechart import Statechart
from giskardpy.motion_statechart.ros_context import RosContextExtension
from semantic_digital_twin.robots.hsrb import HSRBSpeechEngine
from semantic_digital_twin.robots.speech_engine import SpeechEngine
from semantic_digital_twin.world import World
from ..conftest import nodes_of_type
from ...plan_running import robot_executor, run_plan, statechart_of


# %% a speech engine standing in for the robot's


@dataclass(eq=False, kw_only=True)
class SpeechEngineCountingLetters(SpeechEngine):
    """
    A speech engine whose interfaces every ROS installation has, unlike the ones of a
    real robot's speech engine: it is sent the number of letters of a sentence.
    """

    @classproperty
    def topic(cls) -> str:
        return "stand_in_sentences"

    @classproperty
    def message_type(cls) -> str:
        return "std_msgs/msg/String"

    @classmethod
    def create_message(cls, *, message_class: type, sentence: str) -> Any:
        return message_class(data=sentence)

    @classproperty
    def action_name(cls) -> str:
        return "stand_in_talk_request"

    @classproperty
    def action_type(cls) -> str:
        return "example_interfaces/action/Fibonacci"

    @classmethod
    def create_goal(cls, *, goal_class: type, sentence: str) -> Any:
        return goal_class(order=len(sentence))


@dataclass(kw_only=True)
class SpeechEngineServer:
    """
    Serves the action of :class:`SpeechEngineCountingLetters` on a node of its own, and
    says each sentence only once the test releases it.
    """

    node: Node = field(
        default_factory=lambda: rclpy.create_node("stand_in_speech_engine")
    )
    """
    The node the action is served on.
    """

    received_goals: list[Fibonacci.Goal] = field(default_factory=list)
    """
    The goals sent to the speech engine, in order.
    """

    sentence_is_said: threading.Event = field(default_factory=threading.Event)
    """
    Set to finish the sentence being said.
    """

    takes_sentences: threading.Event = field(default_factory=threading.Event)
    """
    Set while the speech engine answers the sentences it is sent; cleared, it leaves
    them unanswered.
    """

    executor: SingleThreadedExecutor = field(default_factory=SingleThreadedExecutor)
    """
    Spins :attr:`node` in a thread of its own.
    """

    def __post_init__(self) -> None:
        """
        Starts serving the action, taking sentences from the start.
        """
        self.takes_sentences.set()
        ActionServer(
            self.node,
            Fibonacci,
            SpeechEngineCountingLetters.action_name,
            self.say,
            goal_callback=self.take_sentence,
        )
        self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin, daemon=True).start()

    @called_positionally
    def take_sentence(self, goal: Fibonacci.Goal) -> GoalResponse:
        """
        :param goal: The sentence sent.
        :return: Acceptance, once :attr:`takes_sentences` is set.
        """
        self.takes_sentences.wait(timeout=5.0)
        return GoalResponse.ACCEPT

    @called_positionally
    def say(self, goal_handle: ServerGoalHandle) -> Fibonacci.Result:
        """
        :param goal_handle: The sentence to say.
        :return: The empty result, once :attr:`sentence_is_said` is set.
        """
        self.received_goals.append(goal_handle.request)
        self.sentence_is_said.wait(timeout=5.0)
        goal_handle.succeed()
        return Fibonacci.Result()

    def stop(self) -> None:
        """
        Releases a sentence still being sent or said and stops serving.
        """
        self.takes_sentences.set()
        self.sentence_is_said.set()
        self.executor.shutdown()
        self.node.destroy_node()


@pytest.fixture
def speech_engine_server(rclpy_node) -> SpeechEngineServer:
    """
    :return: A speech engine serving its action until the test ends.
    """
    server = SpeechEngineServer()
    yield server
    server.stop()


def built_say_sentence(*, task: SaySentence, ros_node: Node) -> SaySentence:
    """
    :param task: The task to build.
    :param ros_node: The node the task reaches the speech engine through.
    :return: `task`, put through the build phase of a statechart.
    """
    context = StatechartContext(world=World())
    context.add_extension(extension=RosContextExtension(ros_node=ros_node))
    Statechart(context=context).add_node(node=task)
    task.build()
    return task


def observation_within(
    *, task: SaySentence, expected: ObservationStateValue, timeout: float = 5.0
) -> ObservationStateValue:
    """
    :return: The observation of `task` once it is `expected`, or the last one after
        `timeout` seconds.
    """
    deadline = time.monotonic() + timeout
    observation = task.on_tick()
    while observation != expected and time.monotonic() < deadline:
        time.sleep(0.01)
        observation = task.on_tick()
    return observation


# %% saying a sentence in simulation


def test_talking_in_simulation_writes_the_sentence_to_the_log(
    hsr_apartment_context, caplog
) -> None:
    """
    A simulated robot has no speaker, so the plan says its sentence into the log and
    goes on.
    """
    _, _, extensions = hsr_apartment_context
    plan = TalkAction(sentence="Hello, I am Toya.")

    with caplog.at_level(
        logging.INFO, logger=coraplex.robot_plans.actions.core.speech.__name__
    ):
        run_plan(plan, extensions)

    assert plan.sentence in caplog.text
    assert [type(node) for node in plan.descendants] == [LogSentence]


# %% saying a sentence on the real robot


def test_a_real_robot_talks_through_its_own_speech_engine(
    hsr_apartment_context,
) -> None:
    """
    On a real robot that has a speech engine, the sentence goes to that engine.
    """
    _, robot, extensions = hsr_apartment_context
    plan = TalkAction(sentence="Hello, I am Toya.")
    executor = robot_executor(extensions)

    executor.prepare(statechart=statechart_of(executor, plan))

    [task] = nodes_of_type(plan, SaySentence)
    assert task.speech_engine is robot.speech_engine


def test_a_real_robot_without_a_speech_engine_keeps_logging(
    pr2_apartment_context,
) -> None:
    """
    A real robot that cannot say anything out loud writes its sentences to the log.
    """
    _, _, extensions = pr2_apartment_context
    plan = TalkAction(sentence="Hello.")
    executor = robot_executor(extensions)

    executor.prepare(statechart=statechart_of(executor, plan))

    assert [type(node) for node in plan.descendants] == [LogSentence]


def test_say_sentence_survives_a_json_round_trip() -> None:
    """
    On the real robot the chart is serialized to the controller, which says the
    sentence.
    """
    task = SaySentence(sentence="Hello.", speech_engine=HSRBSpeechEngine)

    restored = from_json(to_json(task))

    assert (restored.sentence, restored.speech_engine) == (
        task.sentence,
        task.speech_engine,
    )


# %% waiting for the speech engine


def test_the_speech_engine_is_sent_the_sentence(
    rclpy_node, speech_engine_server
) -> None:
    """
    The speech engine receives the goal its own :meth:`SpeechEngine.create_goal` makes
    of the sentence.
    """
    task = built_say_sentence(
        task=SaySentence(sentence="Hello.", speech_engine=SpeechEngineCountingLetters),
        ros_node=rclpy_node,
    )
    speech_engine_server.sentence_is_said.set()

    task.on_start()

    assert observation_within(task=task, expected=ObservationStateValue.TRUE) == (
        ObservationStateValue.TRUE
    )
    assert speech_engine_server.received_goals == [
        SpeechEngineCountingLetters.create_goal(
            goal_class=Fibonacci.Goal, sentence=task.sentence
        )
    ]


def test_the_task_succeeds_only_once_the_sentence_is_said(
    rclpy_node, speech_engine_server
) -> None:
    """
    A sentence that follows starts only after this one, instead of cutting it off.
    """
    task = built_say_sentence(
        task=SaySentence(sentence="Hello.", speech_engine=SpeechEngineCountingLetters),
        ros_node=rclpy_node,
    )
    task.on_start()

    observation_while_saying = observation_within(
        task=task, expected=ObservationStateValue.TRUE, timeout=0.5
    )
    speech_engine_server.sentence_is_said.set()

    assert observation_while_saying == ObservationStateValue.UNKNOWN
    assert observation_within(task=task, expected=ObservationStateValue.TRUE) == (
        ObservationStateValue.TRUE
    )


def test_a_sentence_no_speech_engine_takes_is_left_unsaid(rclpy_node, caplog) -> None:
    """
    A missing speech engine does not stop the plan.
    """
    task = built_say_sentence(
        task=SaySentence(
            sentence="Hello.",
            speech_engine=SpeechEngineCountingLetters,
            server_timeout=0.1,
        ),
        ros_node=rclpy_node,
    )

    with caplog.at_level(
        logging.WARNING, logger=coraplex.robot_plans.actions.core.speech.__name__
    ):
        task.on_start()
        observation = observation_within(task=task, expected=ObservationStateValue.TRUE)

    assert observation == ObservationStateValue.TRUE
    assert task.sentence in caplog.text


def test_a_sentence_the_speech_engine_never_takes_is_left_unsaid(
    rclpy_node, speech_engine_server, caplog
) -> None:
    """
    A sentence lost on its way to the speech engine does not hold up the plan.
    """
    task = built_say_sentence(
        task=SaySentence(
            sentence="Hello.",
            speech_engine=SpeechEngineCountingLetters,
            server_timeout=0.2,
        ),
        ros_node=rclpy_node,
    )
    speech_engine_server.takes_sentences.clear()

    with caplog.at_level(
        logging.WARNING, logger=coraplex.robot_plans.actions.core.speech.__name__
    ):
        task.on_start()
        observation = observation_within(task=task, expected=ObservationStateValue.TRUE)

    assert observation == ObservationStateValue.TRUE
    assert task.sentence in caplog.text
