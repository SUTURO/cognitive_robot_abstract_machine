"""
Human-robot interaction: the robot greets each arriving guest, learns the guest's name and
favourite drink, and introduces the guests who came before.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum
from math import inf

from cramspeech.conversation import Conversation
from cramspeech.exceptions import GuestNotUnderstood
from cramspeech.inference.introduction_model import (
    GuestDetail,
    GuestIntroduction,
    IntroductionModel,
)


# %% Guests
@dataclass(kw_only=True)
class Guest:
    """
    A guest the robot has met.
    """

    name: str
    """
    The name the guest told the robot.
    """

    favourite_drink: str
    """
    The drink the guest likes most.
    """


# %% Sentences
class InteractionSentence(StrEnum):
    """
    What the robot says, with format fields for what it fills in.
    """

    GREETING = (
        "Hi, I'm {robot_name}, nice to meet you. What's your name and what is your "
        "favourite drink?"
    )
    """
    The first question to a new guest.
    """

    NOTHING_UNDERSTOOD = (
        "Sorry, I did not understand you. Could you tell me your name and your "
        "favourite drink, please?"
    )
    """
    Asked when the guest has told the robot neither detail yet.
    """

    NAME_MISSING = (
        "Sorry, I did not catch your name. Could you tell me your name, please?"
    )
    """
    Asked when the guest has not told the robot their name yet.
    """

    FAVOURITE_DRINK_MISSING = (
        "Sorry, I did not catch your favourite drink. What do you like to drink?"
    )
    """
    Asked when the guest has told their name but not their favourite drink.
    """

    REPLY = "Hmmm... I can't drink {favourite_drink}, but nice to meet you, {name}."
    """
    The answer once the robot knows the guest's name and favourite drink.
    """

    EARLIER_GUEST_INTRODUCTION = (
        "{new_guest_name}, this is {earlier_guest_name}. Their favourite drink is "
        "{favourite_drink}."
    )
    """
    Tells a new guest about a guest who came before.
    """

    WAITING_FOR_NEXT_GUEST = "I will wait here for the next guest."
    """
    Said after a guest was met while more guests are expected.
    """


# %% HumanRobotInteraction
@dataclass(kw_only=True)
class HumanRobotInteraction:
    """
    Greets guests one after another and remembers each guest's name and favourite
    drink, to tell every later guest about them.
    """

    conversation: Conversation
    """
    How the robot talks with the guests.
    """

    introduction_model: IntroductionModel
    """
    Reads the name and favourite drink from a guest's answer.
    """

    robot_name: str = "Toya"
    """
    The name the robot introduces itself with.
    """

    guest_count: int = 2
    """
    How many guests the robot welcomes before it stops.
    """

    question_count: int = 4
    """
    The most questions the robot asks one guest, the greeting included.
    """

    answer_timeout: float = 15.0
    """
    Seconds the robot waits for a guest to start answering a question.
    """

    guests: list[Guest] = field(default_factory=list)
    """
    The guests met so far, in order of arrival.
    """

    def welcome_guests(self) -> None:
        """
        Meet :attr:`guest_count` guests: greet each, tell each about the guests who came
        before, and wait for the next guest to say something before greeting them.

        :raises GuestNotUnderstood: When a guest does not tell their name and favourite
            drink within :attr:`question_count` questions.
        :raises MicrophoneStopped: When the microphone stops delivering audio.
        """
        for guest_number in range(1, self.guest_count + 1):
            guest = self.meet_guest()
            sentences = [
                InteractionSentence.REPLY.format(
                    favourite_drink=guest.favourite_drink, name=guest.name
                ),
                *self.earlier_guest_introductions(new_guest=guest),
            ]
            self.guests.append(guest)
            if guest_number == self.guest_count:
                self.conversation.say(sentences=sentences)
                return
            sentences.append(InteractionSentence.WAITING_FOR_NEXT_GUEST)
            self.conversation.say(sentences=sentences)
            self.conversation.hear_answer(timeout=inf)

    def meet_guest(self) -> Guest:
        """
        Greet a guest and ask until the guest has told their name and favourite drink.

        :return: The guest with the name and favourite drink they told.
        :raises GuestNotUnderstood: When the guest has not told both within
            :attr:`question_count` questions.
        :raises MicrophoneStopped: When the microphone stops delivering audio.
        """
        introduction = GuestIntroduction(name=None, favourite_drink=None)
        question = InteractionSentence.GREETING.format(robot_name=self.robot_name)
        for _ in range(self.question_count):
            self.conversation.say(sentences=[question])
            answer = self.conversation.hear_answer(timeout=self.answer_timeout)
            if answer is not None:
                introduction = introduction.merge(
                    later_introduction=self.introduction_model.read_introduction(
                        question=question, answer=answer, robot_name=self.robot_name
                    )
                )
            if not introduction.missing_details:
                return Guest(
                    name=introduction.name, favourite_drink=introduction.favourite_drink
                )
            question = self.follow_up_question(introduction=introduction)
        raise GuestNotUnderstood(
            missing_details=introduction.missing_details,
            question_count=self.question_count,
        )

    def follow_up_question(
        self, *, introduction: GuestIntroduction
    ) -> InteractionSentence:
        """
        :param introduction: What the guest has told so far, with a detail missing.
        :return: The question for what the guest has not told yet, the name first.
        """
        missing_details = introduction.missing_details
        if len(missing_details) == len(GuestDetail):
            return InteractionSentence.NOTHING_UNDERSTOOD
        if GuestDetail.NAME in missing_details:
            return InteractionSentence.NAME_MISSING
        return InteractionSentence.FAVOURITE_DRINK_MISSING

    def earlier_guest_introductions(self, *, new_guest: Guest) -> list[str]:
        """
        :param new_guest: The guest who just arrived.
        :return: One sentence per guest met before, telling *new_guest* their name and
            favourite drink, in order of arrival.
        """
        return [
            InteractionSentence.EARLIER_GUEST_INTRODUCTION.format(
                new_guest_name=new_guest.name,
                earlier_guest_name=earlier_guest.name,
                favourite_drink=earlier_guest.favourite_drink,
            )
            for earlier_guest in self.guests
        ]
