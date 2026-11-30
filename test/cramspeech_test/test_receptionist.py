"""
Welcoming guests: learning each guest's name and favourite drink, asking again for what
is missing, and introducing earlier guests to later ones.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from cramspeech.conversation import Conversation
from cramspeech.exceptions import GuestNotUnderstood
from cramspeech.inference.introduction_model import GuestDetail, IntroductionModel
from cramspeech.receptionist import Guest, Receptionist, ReceptionistSentence

from .dataset.conversation_stand_ins import (
    RecognizerHearingScriptedTurns,
    VoiceWritingDownSentences,
)
from .dataset.language_model_stand_ins import LanguageModelWritingTextsInTurn


# %% Fixtures
def receptionist_hearing(
    *, turns: list[list[str]], model_texts: list[str], guest_count: int
) -> Receptionist:
    """
    :param turns: Per listening, the text of each utterance heard.
    :param model_texts: What the introduction model's language model writes, one text
        per answer.
    :param guest_count: How many guests the receptionist welcomes.
    :return: A receptionist that writes down what it says.
    """
    introduction_model = IntroductionModel(model_path=Path("instruct_model.gguf"))
    introduction_model.language_model = LanguageModelWritingTextsInTurn(
        texts=model_texts
    )
    return Receptionist(
        conversation=Conversation(
            voice=VoiceWritingDownSentences(),
            recognizer=RecognizerHearingScriptedTurns(turns=turns),
        ),
        introduction_model=introduction_model,
        guest_count=guest_count,
    )


def reply(guest: Guest) -> str:
    """
    :return: What the receptionist answers once it knows *guest*.
    """
    return ReceptionistSentence.REPLY.format(
        favourite_drink=guest.favourite_drink, name=guest.name
    )


@pytest.fixture
def anna() -> Guest:
    """
    The first guest.
    """
    return Guest(name="Anna", favourite_drink="iced tea")


@pytest.fixture
def ben() -> Guest:
    """
    The second guest.
    """
    return Guest(name="Ben", favourite_drink="milk")


# %% Welcoming guests
def test_second_guest_learns_the_first_guests_name_and_drink(
    anna: Guest, ben: Guest
) -> None:
    """
    Each guest is greeted and answered; the second also hears about the first.
    """
    receptionist = receptionist_hearing(
        turns=[
            ["I'm Anna and I like ice tea."],
            ["Hello?"],
            ["Ben here, I love milk."],
        ],
        model_texts=[
            '{"name":"Anna","drink":"iced tea"}',
            '{"name":"Ben","drink":"milk"}',
        ],
        guest_count=2,
    )

    receptionist.welcome_guests()

    greeting = ReceptionistSentence.GREETING.format(robot_name=receptionist.robot_name)
    introduction_of_anna = ReceptionistSentence.EARLIER_GUEST_INTRODUCTION.format(
        new_guest_name=ben.name,
        earlier_guest_name=anna.name,
        favourite_drink=anna.favourite_drink,
    )
    assert receptionist.conversation.voice.sentences == [
        greeting,
        f"{reply(anna)} {ReceptionistSentence.WAITING_FOR_NEXT_GUEST}",
        greeting,
        f"{reply(ben)} {introduction_of_anna}",
    ]
    assert receptionist.guests == [anna, ben]


def test_only_the_missing_drink_is_asked_again(anna: Guest) -> None:
    """
    A guest who told only the name is asked for the drink, and the name is kept.
    """
    receptionist = receptionist_hearing(
        turns=[["I'm Anna."], ["Ice tea."]],
        model_texts=[
            '{"name":"Anna","drink":null}',
            '{"name":null,"drink":"iced tea"}',
        ],
        guest_count=1,
    )

    receptionist.welcome_guests()

    assert receptionist.conversation.voice.sentences[1:] == [
        ReceptionistSentence.FAVOURITE_DRINK_MISSING,
        reply(anna),
    ]


def test_follow_up_question_is_given_to_the_model() -> None:
    """
    The model reads the answer to a follow-up question knowing what was asked.
    """
    receptionist = receptionist_hearing(
        turns=[["Cola."], ["Anna."]],
        model_texts=['{"name":null,"drink":"cola"}', '{"name":"Anna","drink":null}'],
        guest_count=1,
    )

    receptionist.welcome_guests()

    prompts = receptionist.introduction_model.language_model.prompts
    assert ReceptionistSentence.NAME_MISSING in prompts[1]


def test_guest_who_never_answers_is_not_understood() -> None:
    """
    After every allowed question went unanswered, the receptionist gives up and says
    what it still does not know.
    """
    receptionist = receptionist_hearing(turns=4 * [[]], model_texts=[], guest_count=1)

    with pytest.raises(GuestNotUnderstood) as not_understood:
        receptionist.welcome_guests()

    assert not_understood.value.missing_details == list(GuestDetail)
    assert receptionist.conversation.voice.sentences[1:] == (
        receptionist.question_count - 1
    ) * [ReceptionistSentence.NOTHING_UNDERSTOOD]
