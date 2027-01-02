"""
Replacing the placeholders in what a plan lets the robot say.
"""

from __future__ import annotations

from dataclasses import replace
from datetime import datetime

import pytest
from cramspeech.execution.introduction import RobotIntroduction
from cramspeech.planning_core.plan_language import SayToken


# %% introduction
@pytest.fixture
def introduction() -> RobotIntroduction:
    """
    What a robot says about itself.
    """
    return RobotIntroduction(
        greeting="Good evening.",
        about_myself="I am a robot.",
        team_name="We are the night shift.",
        team_country="We are from Norway.",
        team_affiliation="We are from nowhere in particular.",
    )


@pytest.mark.parametrize(
    ("text", "expected_sentence"),
    [
        (SayToken.RESULT, "The answer is: 3."),
        (SayToken.TIME, "It is 09:05."),
        (SayToken.TODAY, "Today is Thursday, December 31."),
        (SayToken.TOMORROW, "Tomorrow is Friday, January 1."),
        (SayToken.WEEKDAY, "Today is Thursday."),
        (SayToken.DAY_OF_MONTH, "Today is day 31 of the month."),
        ("Dinner is ready.", "Dinner is ready."),
    ],
)
def test_placeholder_becomes_a_sentence_and_text_stays(
    introduction: RobotIntroduction, text: str, expected_sentence: str
) -> None:
    """
    Tomorrow is in the next year.
    """
    sentence = introduction.create_sentence(
        text=text, last_answer="3", now=datetime(2026, 12, 31, 9, 5)
    )

    assert sentence == expected_sentence


def test_robot_reports_what_it_found_out_in_its_own_words(
    introduction: RobotIntroduction,
) -> None:
    """
    A robot with several commands says which of them it answers.
    """
    introduction = replace(
        introduction,
        answer="There are {answer} cups.",
        missing_answer="I did not count the cups.",
    )

    sentences = [
        introduction.create_sentence(
            text=SayToken.RESULT, last_answer=last_answer, now=datetime.now()
        )
        for last_answer in ("3", None)
    ]

    assert sentences == ["There are 3 cups.", introduction.missing_answer]


def test_robot_introduces_itself_in_its_own_words(
    introduction: RobotIntroduction,
) -> None:
    """
    Nothing about the robot or its team is fixed.
    """
    sentences = {
        token: introduction.create_sentence(
            text=token, last_answer=None, now=datetime.now()
        )
        for token in SayToken
    }

    assert (
        sentences
        | {
            SayToken.GREETING: introduction.greeting,
            SayToken.ABOUT_MYSELF: introduction.about_myself,
            SayToken.TEAM_NAME: introduction.team_name,
            SayToken.TEAM_COUNTRY: introduction.team_country,
            SayToken.TEAM_AFFILIATION: introduction.team_affiliation,
        }
        == sentences
    )
    assert not set(sentences.values()) & set(SayToken)
