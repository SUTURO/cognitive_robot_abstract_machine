"""
The grammar that holds a plan model to queries about the world and to plans that name
only rooms and places it has seen.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from enum import StrEnum

from cramspeech.inference.conversation import QueryTurn
from cramspeech.planning_core.eql import QueryVariable
from cramspeech.planning_core.plan_language import PlanKeyword, PlanStep
from cramspeech.planning_core.world import PlaceCapability


# %% vocabulary
class GrammarRule(StrEnum):
    """
    The names of the rules of a turn grammar.
    """

    ROOT = "root"
    """
    The whole turn.
    """

    TOOL_CALLS = "tool-calls"
    """
    One or more calls of the world query tool.
    """

    QUERY = "query"
    """
    The query text of one call of the world query tool.
    """

    PLAN = "plan"
    """
    Command plans separated by a blank line.
    """

    COMMAND = "command"
    """
    The steps of one command, one per line.
    """

    STEP = "step"
    """
    One call of the plan language.
    """

    LOCATION = "location"
    """
    A room or place an answer has shown, as a quoted string.
    """

    STRING = "string"
    """
    Any quoted JSON string.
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

    maximum_query_count: int = 4
    """
    The most queries of one turn, so that a turn always ends.
    """

    maximum_command_count: int = 3
    """
    The most commands of a plan, as many as one instruction has.
    """

    maximum_step_count: int = 16
    """
    The most steps of one command, so that a turn always ends.
    """

    @staticmethod
    def quote(*, text: str) -> str:
        """
        :param text: Text the turn writes as it is.
        :return: The text as a literal of the grammar.
        """
        return json.dumps(text, ensure_ascii=False)

    def to_gbnf_text(self) -> str:
        """
        :return: The grammar in the GBNF format of llama.cpp.
        """
        line_feed = self.quote(text="\n")
        blank_line = self.quote(text="\n\n")
        rules = {
            GrammarRule.ROOT: (
                f"{GrammarRule.TOOL_CALLS} | {GrammarRule.PLAN}"
                if self.allows_queries
                else GrammarRule.PLAN
            ),
            GrammarRule.TOOL_CALLS: self.tool_calls_rule(),
            GrammarRule.QUERY: self.query_rule(),
            GrammarRule.PLAN: (
                f"{GrammarRule.COMMAND} ({blank_line} {GrammarRule.COMMAND})"
                f"{{0,{self.maximum_command_count - 1}}}"
            ),
            GrammarRule.COMMAND: (
                f"{GrammarRule.STEP} ({line_feed} {GrammarRule.STEP})"
                f"{{0,{self.maximum_step_count - 1}}}"
            ),
            GrammarRule.STEP: " | ".join(
                self.step_rule(step_class=step_class)
                for step_class in PlanStep.parse_table.values()
            ),
            GrammarRule.LOCATION: " | ".join(
                self.quote(text=json.dumps(identifier, ensure_ascii=False))
                for identifier in sorted(self.location_identifiers)
            ),
            GrammarRule.STRING: (
                r'"\"" ([^"\\\x00-\x1f] | "\\" (["\\bfnrt] | "u" '
                r'[0-9a-fA-F] [0-9a-fA-F] [0-9a-fA-F] [0-9a-fA-F]))* "\""'
            ),
        }
        return "\n".join(f"{name} ::= {rule}" for name, rule in rules.items()) + "\n"

    # %% queries

    def tool_calls_rule(self) -> str:
        """
        :return: One to :attr:`maximum_query_count` calls of the world query tool.
        """
        call = (
            f"{self.quote(text=QueryTurn.call_start)} {GrammarRule.QUERY} "
            f"{self.quote(text=QueryTurn.call_end)}"
        )
        line_feed = self.quote(text="\n")
        return f"{call} ({line_feed} {call}){{0,{self.maximum_query_count - 1}}}"

    def query_rule(self) -> str:
        """
        :return: A query for rooms, places or items.
        """
        selections = " | ".join(
            self.selection_rule(variable=variable) for variable in QueryVariable
        )
        return f"{self.quote(text='an(entity(')} ({selections}) {self.quote(text=')')}"

    def selection_rule(self, *, variable: QueryVariable) -> str:
        """
        :param variable: The kind of thing a query asks for.
        :return: The variable with up to four conditions, each a test, a combination of
            two or three tests, or a negated test.
        """
        close, separator = self.quote(text=")"), self.quote(text=", ")
        test = f"({' | '.join(self.test_rules(variable=variable))})"
        combination = (
            f"({self.quote(text='and_(')} | {self.quote(text='or_(')}) "
            f"{test} ({separator} {test}){{1,2}} {close}"
        )
        condition = (
            f"({test} | {combination} | {self.quote(text='not_(')} {test} {close})"
        )
        return (
            f"{self.quote(text=f'{variable})')} ({self.quote(text='.where(')} "
            f"{condition} ({separator} {condition}){{0,3}} {close})?"
        )

    def test_rules(self, *, variable: QueryVariable) -> list[str]:
        """
        :param variable: The kind of thing a query asks for.
        :return: What a condition can test: a name, and for places and items also what
            the place can be used for and whether it is open.
        """
        close, separator = self.quote(text=")"), self.quote(text=", ")
        names = " | ".join(
            self.quote(text=path)
            for path in {
                QueryVariable.ROOM: ("room.names",),
                QueryVariable.PLACE: ("place.names", "place.room.names"),
                QueryVariable.ITEM: (
                    "item.names",
                    "item.place.names",
                    "item.room.names",
                ),
            }[variable]
        )
        quote = self.quote(text="'")
        word = rf"{quote} [ !#-&(-Z_a-z\u00a0-\ud7ff]{{1,48}} {quote}"
        name_test = (
            f"{self.quote(text='contains(')} ({names}) {separator} {word} {close}"
        )
        if variable is QueryVariable.ROOM:
            return [name_test]
        place = "place" if variable is QueryVariable.PLACE else "item.place"
        capabilities = " | ".join(
            self.quote(text=f"'{capability}'") for capability in PlaceCapability
        )
        return [
            name_test,
            f"{self.quote(text=f'contains({place}.capabilities, ')} "
            f"({capabilities}) {close}",
            f"{self.quote(text=f'{place}.is_open')} "
            f"({self.quote(text=' == ')} | {self.quote(text=' != ')}) "
            f"({self.quote(text='True')} | {self.quote(text='False')})",
        ]

    # %% plans

    def step_rule(self, *, step_class: type[PlanStep]) -> str:
        """
        :param step_class: A step of the plan language.
        :return: Its call, the first keyword required, the others as the step declares
            them.
        """
        required = step_class.required_keywords()
        first_keyword, *other_keywords = step_class.keyword_fields()
        arguments = self.argument_rule(keyword=first_keyword)
        for keyword in other_keywords:
            argument = f"{self.quote(text=', ')} {self.argument_rule(keyword=keyword)}"
            arguments += f" {argument}" if keyword in required else f" ({argument})?"
        return (
            f"({self.quote(text=f'{step_class.action_name}(')} {arguments} "
            f"{self.quote(text=')')})"
        )

    def argument_rule(self, *, keyword: PlanKeyword) -> str:
        """
        :param keyword: A keyword of a step.
        :return: The keyword with its value: a known location, a member of a closed
            enumeration, or any string.
        """
        name = self.quote(text=f"{keyword}=")
        if keyword in (PlanKeyword.LOCATION, PlanKeyword.DESTINATION):
            return f"{name} {GrammarRule.LOCATION}"
        if keyword in PlanStep.closed_keyword_enums:
            members = " | ".join(
                self.quote(text=json.dumps(member.value))
                for member in PlanStep.closed_keyword_enums[keyword]
            )
            return f"{name} ({members})"
        return f"{name} {GrammarRule.STRING}"
