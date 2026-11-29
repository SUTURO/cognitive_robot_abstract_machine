"""
Tests of the action that lets the robot say a sentence.
"""

from __future__ import annotations

# %% imports
import logging
import time

import pytest
from krrood.adapters.json_serializer import from_json, to_json

import coraplex.robot_plans.actions.core.speech
from coraplex.robot_plans.actions.core.speech import (
    LogSentence,
    PublishSentence,
    TalkAction,
)
from cramph.context import StatechartContext
from cramph.data_types import ObservationStateValue
from cramph.statechart import Statechart
from giskardpy.motion_statechart.ros_context import RosContextExtension
from semantic_digital_twin.robots.hsrb import HSRBSpeechEngine
from ..conftest import nodes_of_type
from ...plan_running import robot_executor, run_plan, statechart_of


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

    executor.prepare(statechart_of(executor, plan))

    [task] = nodes_of_type(plan, PublishSentence)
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

    executor.prepare(statechart_of(executor, plan))

    assert [type(node) for node in plan.descendants] == [LogSentence]


def test_publish_sentence_survives_a_json_round_trip() -> None:
    """
    On the real robot the chart is serialized to the controller, which says the
    sentence.
    """
    task = PublishSentence(sentence="Hello.", speech_engine=HSRBSpeechEngine)

    restored = from_json(to_json(task))

    assert (restored.sentence, restored.speech_engine) == (
        task.sentence,
        task.speech_engine,
    )


def test_publish_sentence_hands_the_sentence_to_the_speech_engine(
    hsr_apartment_context, rclpy_node
) -> None:
    """
    The sentence reaches the HSR's speech engine as the message that engine reads.
    """
    voice_messages = pytest.importorskip("tmc_voice_msgs.msg")
    world, _, _ = hsr_apartment_context
    received = []
    rclpy_node.create_subscription(
        voice_messages.Voice, HSRBSpeechEngine.topic, received.append, 10
    )
    context = StatechartContext(world=world)
    context.add_extension(extension=RosContextExtension(ros_node=rclpy_node))
    task = PublishSentence(sentence="Hello.", speech_engine=HSRBSpeechEngine)
    Statechart(context=context).add_node(node=task)
    task.build()

    task.on_start()
    for _ in range(20):
        if received:
            break
        time.sleep(0.1)

    assert task.on_tick() == ObservationStateValue.TRUE
    assert [(message.sentence, message.language) for message in received] == [
        (task.sentence, voice_messages.Voice.ENGLISH)
    ]
