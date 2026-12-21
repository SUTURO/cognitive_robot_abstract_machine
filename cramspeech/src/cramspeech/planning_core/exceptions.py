"""
The errors of reading plan text.
"""

from __future__ import annotations

from abc import ABC
from collections.abc import Iterable
from dataclasses import dataclass

from krrood.exceptions import DataclassException
from typing_extensions import Any, Self


# %% plan text
@dataclass(kw_only=True)
class PlanLanguageError(DataclassException, ABC):
    """
    Text that is not in the plan language.
    """

    @classmethod
    def find_first(cls, *, parts: Iterable[Any]) -> Self | None:
        """
        :param parts: What the parts of a text were read as.
        :return: The first error among them, if any.
        """
        return next((part for part in parts if isinstance(part, cls)), None)


@dataclass(kw_only=True)
class MalformedPlanStatement(PlanLanguageError):
    """
    Plan text that is no call of the plan language, or a call with keywords or values
    its action does not take.
    """

    statement_text: str
    """
    The text that could not be read.
    """

    def error_message(self) -> str:
        return (
            f"The plan text {self.statement_text!r} is not a call with the keywords and "
            "values its action takes."
        )

    def suggest_correction(self) -> str:
        return 'Write each line as action(keyword="value").'


@dataclass(kw_only=True)
class UnknownPlanStep(PlanLanguageError):
    """
    A call whose action and first keyword no plan step has.
    """

    action_name: str
    """
    The name of the called action.
    """

    first_keyword: str
    """
    The first keyword argument of the call.
    """

    def error_message(self) -> str:
        return (
            f"No plan step is called as {self.action_name}({self.first_keyword}=...)."
        )

    def suggest_correction(self) -> str:
        return "Use one of the actions and keywords of the plan language."
