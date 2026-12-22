"""
What a plan model may write in one turn.
"""

from __future__ import annotations

import json
import re

import pytest
from cramspeech.inference.conversation import QueryTurn
from cramspeech.inference.resource_files import InferenceResourcePath
from cramspeech.inference.turn_grammar import GrammarRule, TurnGrammar
from cramspeech.planning_core.eql import EqlQuery, WorldQueryEngine
from cramspeech.planning_core.plan_language import PlanKeyword, PlanStep, SayToken
from cramspeech.planning_core.world import (
    PlaceCapability,
    WorldGraph,
    WorldSnapshot,
)
from llama_cpp import llama_sampler_init_grammar


# %% grammar
@pytest.mark.parametrize("allows_queries", [True, False])
def test_grammar_is_one_llama_cpp_reads(allows_queries: bool) -> None:
    """
    It answers a grammar with a mistake with a null pointer.
    """
    grammar = TurnGrammar(
        location_identifiers=frozenset({"kitchen_1"}), allows_queries=allows_queries
    )

    assert llama_sampler_init_grammar(None, grammar.to_gbnf_text().encode(), b"root")


def read_rules(*, grammar: TurnGrammar) -> dict[str, str]:
    """
    :return: Every rule of the grammar by its name.
    """
    lines = grammar.to_gbnf_text().splitlines()
    return dict(line.split(" ::= ") for line in lines if " ::= " in line)


@pytest.fixture
def grammar() -> TurnGrammar:
    """
    :return: The grammar of a turn that has seen two places.
    """
    return TurnGrammar(location_identifiers=frozenset({"kitchen_1", "K\u00fcche_2"}))


@pytest.mark.parametrize(
    "allows_queries, turns",
    [
        (True, [GrammarRule.TOOL_CALLS, GrammarRule.PLAN]),
        (False, [GrammarRule.PLAN]),
    ],
)
def test_the_last_turn_is_a_plan(
    allows_queries: bool, turns: list[GrammarRule]
) -> None:
    """
    Only a turn that may still query the world may call the tool.
    """
    grammar = TurnGrammar(
        location_identifiers=frozenset({"kitchen_1"}), allows_queries=allows_queries
    )

    assert read_rules(grammar=grammar)[GrammarRule.ROOT].split(" | ") == turns


def test_a_location_is_one_the_grammar_is_given(grammar: TurnGrammar) -> None:
    """
    Each is written as the quoted string of the plan.
    """
    literals = read_rules(grammar=grammar)[GrammarRule.LOCATION].split(" | ")

    identifiers = [json.loads(json.loads(literal)) for literal in literals]
    assert identifiers == sorted(grammar.location_identifiers)


def test_places_and_spoken_texts_of_a_step_are_restricted(
    grammar: TurnGrammar,
) -> None:
    """
    No location, destination or spoken text of any step is just any string.
    """
    step_rule = read_rules(grammar=grammar)[GrammarRule.STEP]

    values = {
        keyword: set(re.findall(rf'"{keyword}=" ([a-z]+)', step_rule))
        for keyword in (
            PlanKeyword.LOCATION,
            PlanKeyword.DESTINATION,
            PlanKeyword.TEXT,
        )
    }

    assert values == {
        PlanKeyword.LOCATION: {GrammarRule.LOCATION},
        PlanKeyword.DESTINATION: {GrammarRule.LOCATION},
        PlanKeyword.TEXT: {GrammarRule.TEXT},
    }


@pytest.mark.parametrize("step_class", PlanStep.parse_table.values())
def test_only_the_arguments_a_step_can_leave_out_are_optional(
    grammar: TurnGrammar, step_class: type[PlanStep]
) -> None:
    """
    A plan without a required argument would be unreadable.
    """
    rule = grammar.step_rule(step_class=step_class)

    optional_keywords = set(re.findall(r'\(", " "(\w+)=', rule))

    assert optional_keywords == (
        set(step_class.keyword_fields()) - step_class.required_keywords()
    )


def test_a_spoken_text_may_be_every_placeholder(grammar: TurnGrammar) -> None:
    """
    Any other angle brackets in a spoken text would make the plan unreadable, so the
    grammar lists the placeholders one by one.
    """
    rules = read_rules(grammar=grammar)

    literals = rules[GrammarRule.PLACEHOLDER].split(" | ")

    assert rules[GrammarRule.TEXT].split(" | ")[0] == GrammarRule.PLACEHOLDER
    assert [json.loads(json.loads(literal)) for literal in literals] == list(SayToken)


def test_a_tool_call_is_written_as_a_query_turn_reads_it(
    grammar: TurnGrammar,
) -> None:
    """
    A turn is read back without a check, so the grammar has to hold the model to it.
    """
    call = (
        f"{grammar.quote(text=QueryTurn.call_start)} query "
        f"{grammar.quote(text=QueryTurn.call_end)}"
    )

    assert read_rules(grammar=grammar)["tool-call"] == call


# %% planning prompt
def test_planning_prompt_describes_the_tool_as_it_is() -> None:
    """
    The world can answer every example query, and every capability of a place is named.
    """
    prompt = InferenceResourcePath.PLANNING_PROMPT.read_text()
    examples = [
        line.split(": ", 1)[1] for line in prompt.splitlines() if line.startswith("- ")
    ]
    empty_world = WorldSnapshot(
        world_graph=WorldGraph(rooms=(), places=(), objects=()),
        robot_location="kitchen_1",
    )

    answers = [
        WorldQueryEngine(snapshot=empty_world).answer_query(query=EqlQuery(eql=example))
        for example in examples
    ]

    assert answers == ["No matches."] * 4
    assert f"Capabilities: {', '.join(PlaceCapability)}." in prompt
