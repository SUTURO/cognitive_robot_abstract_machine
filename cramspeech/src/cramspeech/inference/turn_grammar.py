"""
The grammar that holds a plan model to queries about the world and to plans that name
only rooms and places it has seen.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from enum import StrEnum

from typing_extensions import Iterable

from cramspeech.inference.resource_files import InferenceResourcePath
from cramspeech.planning_core.plan_language import PlanKeyword, PlanStep, SayToken
from cramspeech.inference.named_world import PlaceCapability


# %% vocabulary
class GrammarRule(StrEnum):
    """
    The names of the grammar rules that a turn grammar writes or refers to.
    """

    ROOT = "root"
    """
    The whole turn.
    """

    TOOL_CALLS = "tool-calls"
    """
    One or more calls of the world query tool.
    """

    PLAN = "plan"
    """
    Command plans separated by a blank line.
    """

    STEP = "step"
    """
    One call of the plan language.
    """

    LOCATION = "location"
    """
    A room or place an answer has shown, as a quoted string.
    """

    CAPABILITY = "capability"
    """
    What a query can ask a place to be used for.
    """

    PLACEHOLDER = "placeholder"
    """
    A part of a spoken text that the robot fills in.
    """

    STRING = "string"
    """
    Any quoted string that is not blank.
    """

    TEXT = "text"
    """
    What the robot says: a placeholder, or a quoted string that is not blank and has no
    angle brackets.
    """


# %% grammar
@dataclass(frozen=True, kw_only=True)
class TurnGrammar:
    """
    The llama.cpp grammar of the next turn of a plan model: queries about the world, or
    a plan whose locations are all known.
    """

    location_identifiers: frozenset[str]
    """
    The rooms and places a plan may name, at least one.
    """

    allows_queries: bool = True
    """
    Whether the turn may query the world instead of giving the plan.
    """

    @staticmethod
    def quote(*, text: str) -> str:
        """
        :param text: Text the turn writes as it is.
        :return: The text as a literal of the grammar.
        """
        return json.dumps(text, ensure_ascii=False)

    def render_alternatives(self, *, texts: Iterable[str]) -> str:
        """
        :param texts: The texts to choose from.
        :return: Any one of the texts.
        """
        return " | ".join(self.quote(text=text) for text in texts)

    def to_gbnf_text(self) -> str:
        """
        :return: The grammar in the GBNF format of llama.cpp.
        """
        rules = {
            GrammarRule.ROOT: (
                f"{GrammarRule.TOOL_CALLS} | {GrammarRule.PLAN}"
                if self.allows_queries
                else GrammarRule.PLAN
            ),
            GrammarRule.STEP: " | ".join(
                self.render_step_rule(step_class=step_class)
                for step_class in PlanStep.parse_table.values()
            ),
            GrammarRule.LOCATION: self.render_alternatives(
                texts=(
                    json.dumps(identifier, ensure_ascii=False)
                    for identifier in sorted(self.location_identifiers)
                )
            ),
            GrammarRule.CAPABILITY: self.render_alternatives(
                texts=(f"'{capability}'" for capability in PlaceCapability)
            ),
            GrammarRule.PLACEHOLDER: self.render_alternatives(
                texts=map(json.dumps, SayToken)
            ),
        }
        return InferenceResourcePath.TURN_GRAMMAR.read_text() + "".join(
            f"{name} ::= {rule}\n" for name, rule in rules.items()
        )

    # %% plans

    def render_step_rule(self, *, step_class: type[PlanStep]) -> str:
        """
        :param step_class: A step of the plan language.
        :return: Its call, the first keyword required, the others as the step declares
            them.
        """
        required = step_class.required_keywords()
        first_keyword, *other_keywords = step_class.keyword_fields()
        arguments = self.render_argument_rule(keyword=first_keyword)
        for keyword in other_keywords:
            argument = (
                f"{self.quote(text=', ')} {self.render_argument_rule(keyword=keyword)}"
            )
            arguments += f" {argument}" if keyword in required else f" ({argument})?"
        return (
            f"({self.quote(text=f'{step_class.action_name}(')} {arguments} "
            f"{self.quote(text=')')})"
        )

    def render_argument_rule(self, *, keyword: PlanKeyword) -> str:
        """
        :param keyword: A keyword of a step.
        :return: The keyword with its value: a known location, a member of a closed
            enumeration, a text to say, or any string.
        """
        name = self.quote(text=f"{keyword}=")
        if keyword in (PlanKeyword.LOCATION, PlanKeyword.DESTINATION):
            return f"{name} {GrammarRule.LOCATION}"
        if keyword is PlanKeyword.TEXT:
            return f"{name} {GrammarRule.TEXT}"
        if keyword in PlanStep.closed_keyword_enums:
            members = self.render_alternatives(
                texts=map(json.dumps, PlanStep.closed_keyword_enums[keyword])
            )
            return f"{name} ({members})"
        return f"{name} {GrammarRule.STRING}"
