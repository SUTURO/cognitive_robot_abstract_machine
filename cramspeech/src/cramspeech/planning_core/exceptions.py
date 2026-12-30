"""
The errors of reading plan text.
"""

from __future__ import annotations

from abc import ABC
from dataclasses import dataclass
from enum import StrEnum

from krrood.exceptions import DataclassException


# %% plan text
class PlanStatementFlaw(StrEnum):
    """
    What is wrong with a statement of a plan, in words that complete a sentence about
    it.
    """

    NO_CALL = "it is not one call with double-quoted keyword arguments that hold text"
    """
    The text is not written like a call, or a value in it is empty.
    """

    UNKNOWN_CALL = "no action has this name and starts with this keyword"
    """
    No step has the action and the first keyword of the call.
    """

    WRONG_KEYWORDS = "its keywords are not the ones its action takes, in their order"
    """
    A keyword is missing, unknown, written twice or in the wrong place.
    """

    BLANK_VALUE = "one of its values is blank"
    """
    A value holds no text or only whitespace.
    """

    UNKNOWN_WORD = "a superlative, feature or placeholder in it does not exist"
    """
    A value is not in the vocabulary of its keyword.
    """


@dataclass(kw_only=True)
class PlanLanguageError(DataclassException, ABC):
    """
    Text that is not in the plan language.
    """


@dataclass(kw_only=True)
class MalformedPlanStatement(PlanLanguageError):
    """
    Plan text that is no call of the plan language, or a call whose keywords, their
    order or values are not the ones its action takes.
    """

    statement_text: str
    """
    The text of the statement.
    """

    flaw: PlanStatementFlaw
    """
    What is wrong with the text.
    """

    def error_message(self) -> str:
        return (
            f"The plan text {self.statement_text!r} is no call of the plan language: "
            f"{self.flaw}."
        )

    def suggest_correction(self) -> str:
        return (
            'Write one call per line as action(keyword="value"), with an action of the '
            "plan language. Give every required keyword of the action, no keyword it does "
            "not take, none twice and none without a value, in the order of the step's "
            "fields and with one space after each comma. Take superlatives, features and "
            "placeholders from the plan language, and use angle brackets only for a "
            "placeholder that is the whole text."
        )
