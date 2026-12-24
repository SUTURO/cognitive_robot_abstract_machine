"""
The errors of reading plan text and query text.
"""

from __future__ import annotations

from abc import ABC
from dataclasses import dataclass

from krrood.exceptions import DataclassException


# %% plan text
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
    The text that could not be read.
    """

    def error_message(self) -> str:
        return f"The plan text {self.statement_text!r} is no call of the plan language."

    def suggest_correction(self) -> str:
        return (
            'Write one call per line as action(keyword="value"), with an action of the '
            "plan language. Give every required keyword of the action, no keyword it does "
            "not take, none twice and none without a value, in the order of the step's "
            "fields and with one space after each comma. Take superlatives, features and "
            "placeholders from the plan language, and use angle brackets only for a "
            "placeholder that is the whole text."
        )


# %% query text
@dataclass(kw_only=True)
class UnsupportedQuerySyntax(DataclassException):
    """
    Raised when a query about the world uses a name or an operation that means nothing
    in one.
    """

    query_part: str
    """
    The part of the query that has no meaning.
    """

    def error_message(self) -> str:
        return f"A query about the world cannot use {self.query_part!r}."

    def suggest_correction(self) -> str:
        return (
            "Ask for room, place or item with an, entity, where, contains, and_, or_ and "
            "not_, compare with == or !=, and use only the fields the planning prompt "
            "names."
        )
