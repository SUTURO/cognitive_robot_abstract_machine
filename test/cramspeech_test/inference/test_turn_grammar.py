"""
What a plan model may write in one turn.
"""

from __future__ import annotations

import pytest
from cramspeech.inference.resource_files import InferenceResourcePath
from cramspeech.inference.turn_grammar import TurnGrammar
from cramspeech.planning_core.eql import EqlQuery, WorldQueryEngine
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
