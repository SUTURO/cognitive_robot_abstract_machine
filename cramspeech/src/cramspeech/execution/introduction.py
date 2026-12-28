"""
What a robot says in place of the placeholders of a plan.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timedelta

from cramspeech.planning_core.plan_language import SayToken


# %% introduction
@dataclass(kw_only=True)
class RobotIntroduction:
    """
    The sentences a robot says about itself and its team, which :meth:`create_sentence`
    completes with those about the time and the outcome of a command.
    """

    greeting: str
    """
    Greets a person.
    """

    about_myself: str
    """
    Tells who the robot is.
    """

    team_name: str
    """
    Tells what the team is called.
    """

    team_country: str
    """
    Tells which country the team is from.
    """

    team_affiliation: str
    """
    Tells which institution the team belongs to.
    """

    answer: str = "The answer is: {answer}."
    """
    Tells what the robot found out, which stands for ``{answer}``.
    """

    missing_answer: str = "I have no result to report."
    """
    Tells that the robot found nothing out.
    """

    def create_sentence(
        self, *, text: SayToken | str, last_answer: str | None, now: datetime
    ) -> str:
        """
        :param text: What a plan lets the robot say.
        :param last_answer: What the robot found out before, if anything.
        :param now: The current time.
        :return: The text, with a placeholder replaced by the sentence it stands for.
        """
        tomorrow = now + timedelta(days=1)
        sentences: dict[str, str] = {
            SayToken.RESULT: (
                self.missing_answer
                if last_answer is None
                else self.answer.format(answer=last_answer)
            ),
            SayToken.GREETING: self.greeting,
            SayToken.TIME: f"It is {now:%H:%M}.",
            SayToken.TODAY: f"Today is {now:%A, %B} {now.day}.",
            SayToken.TOMORROW: f"Tomorrow is {tomorrow:%A, %B} {tomorrow.day}.",
            SayToken.ABOUT_MYSELF: self.about_myself,
            SayToken.TEAM_NAME: self.team_name,
            SayToken.TEAM_COUNTRY: self.team_country,
            SayToken.TEAM_AFFILIATION: self.team_affiliation,
            SayToken.WEEKDAY: f"Today is {now:%A}.",
            SayToken.DAY_OF_MONTH: f"Today is day {now.day} of the month.",
            SayToken.NOT_FOUND: "I am sorry, I could not find that.",
            SayToken.CANNOT_DO: "I am sorry, I cannot do that.",
        }
        return sentences.get(text, text)
