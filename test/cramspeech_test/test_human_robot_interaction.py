"""
Welcoming guests: learning each guest's name and favourite drink, asking again for what
is missing, and introducing earlier guests to later ones.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from cramspeech.inference.introduction_model import GuestDetail, IntroductionModel

from .dataset.conversation_stand_ins import (
    RecognizerHearingScriptedTurns,
    VoiceWritingDownSentences,
)
from .dataset.demo_modules import HumanRobotInteractionDemoModule
from .dataset.language_model_stand_ins import LanguageModelWritingTextsInTurn

demo = HumanRobotInteractionDemoModule.DEMO.load()
Conversation = demo.Conversation
Guest = demo.Guest
GuestNotUnderstood = demo.GuestNotUnderstood
HumanRobotInteraction = demo.HumanRobotInteraction
InteractionSentence = demo.InteractionSentence


# %% Fixtures
def interaction_hearing(
    *, turns: list[list[str]], model_texts: list[str], guest_count: int
) -> HumanRobotInteraction:
    """
    :param turns: Per listening, the text of each utterance heard.
    :param model_texts: What the introduction model's language model writes, one text
        per answer.
    :param guest_count: How many guests the robot welcomes.
    :return: An interaction that writes down what the robot says.
    """
    introduction_model = IntroductionModel(model_path=Path("instruct_model.gguf"))
    introduction_model.language_model = LanguageModelWritingTextsInTurn(
        texts=model_texts
    )
    return HumanRobotInteraction(
        conversation=Conversation(
            voice=VoiceWritingDownSentences(),
            recognizer=RecognizerHearingScriptedTurns(turns=turns),
        ),
        introduction_model=introduction_model,
        guest_count=guest_count,
    )


def reply(guest: Guest) -> str:
    """
    :return: What the robot answers once it knows *guest*.
    """
    return InteractionSentence.REPLY.format(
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
    interaction = interaction_hearing(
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

    interaction.welcome_guests()

    greeting = InteractionSentence.GREETING.format(robot_name=interaction.robot_name)
    introduction_of_anna = InteractionSentence.EARLIER_GUEST_INTRODUCTION.format(
        new_guest_name=ben.name,
        earlier_guest_name=anna.name,
        favourite_drink=anna.favourite_drink,
    )
    assert interaction.conversation.voice.sentences == [
        greeting,
        f"{reply(anna)} {InteractionSentence.WAITING_FOR_NEXT_GUEST}",
        greeting,
        f"{reply(ben)} {introduction_of_anna}",
    ]
    assert interaction.guests == [anna, ben]


def test_only_the_missing_drink_is_asked_again(anna: Guest) -> None:
    """
    A guest who told only the name is asked for the drink, and the name is kept.
    """
    interaction = interaction_hearing(
        turns=[["I'm Anna."], ["Ice tea."]],
        model_texts=[
            '{"name":"Anna","drink":null}',
            '{"name":null,"drink":"iced tea"}',
        ],
        guest_count=1,
    )

    interaction.welcome_guests()

    assert interaction.conversation.voice.sentences[1:] == [
        InteractionSentence.FAVOURITE_DRINK_MISSING,
        reply(anna),
    ]


def test_follow_up_question_is_given_to_the_model() -> None:
    """
    The model reads the answer to a follow-up question knowing what was asked.
    """
    interaction = interaction_hearing(
        turns=[["Cola."], ["Anna."]],
        model_texts=['{"name":null,"drink":"cola"}', '{"name":"Anna","drink":null}'],
        guest_count=1,
    )

    interaction.welcome_guests()

    prompts = interaction.introduction_model.language_model.prompts
    assert InteractionSentence.NAME_MISSING in prompts[1]


def test_guest_who_never_answers_is_not_understood() -> None:
    """
    After every allowed question went unanswered, the robot gives up and says what it
    still does not know.
    """
    interaction = interaction_hearing(turns=4 * [[]], model_texts=[], guest_count=1)

    with pytest.raises(GuestNotUnderstood) as not_understood:
        interaction.welcome_guests()

    assert not_understood.value.missing_details == list(GuestDetail)
    assert interaction.conversation.voice.sentences[1:] == (
        interaction.question_count - 1
    ) * [InteractionSentence.NOTHING_UNDERSTOOD]
