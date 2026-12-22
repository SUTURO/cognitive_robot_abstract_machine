"""
Writing the conversation of a plan model and reading its queries.
"""

from __future__ import annotations

import pytest
from cramspeech.inference.conversation import (
    ChatMarkup,
    PlanningConversation,
    QueryExchange,
    QueryTurn,
)
from cramspeech.inference.exceptions import MalformedToolCall
from cramspeech.inference.resource_files import InferenceResourcePath
from cramspeech.planning_core.eql import EqlQuery

from ..dataset.dataset_files import ModelPromptFile


# %% conversation
@pytest.fixture
def query_turn() -> QueryTurn:
    """
    :return: A turn that asks for the milk and for every room.
    """
    return QueryTurn(
        queries=(
            EqlQuery(eql="an(entity(item).where(contains(item.names, 'milk')))"),
            EqlQuery(eql="an(entity(room))"),
        )
    )


def test_prompt_holds_the_instruction_the_queries_and_their_answers(
    query_turn: QueryTurn,
) -> None:
    """
    The model understands only the chat format it was trained on, tag for tag.
    """
    conversation = PlanningConversation(
        instruction="Bring me the milk.", robot_location="living_room_1"
    ).append(
        exchange=QueryExchange(
            turn=query_turn,
            answers=("kitchen_1: table_1 (milk_1)", "kitchen_1: table_1"),
        )
    )

    prompt = conversation.to_prompt()

    assert prompt == ModelPromptFile.PLANNING_CONVERSATION.read_text().format(
        planning_prompt=InferenceResourcePath.PLANNING_PROMPT.read_text().strip()
    )


# %% queries
def test_queries_are_read_back_from_their_text(query_turn: QueryTurn) -> None:
    """
    The turn has more than one query, which stay apart and in order.
    """
    assert QueryTurn.read_text(text=query_turn.to_text()) == query_turn


@pytest.mark.parametrize(
    "removed_ending",
    [QueryTurn.call_end, f"\n{ChatMarkup.TOOL_CALL_END}", ChatMarkup.TOOL_CALL_END],
)
def test_cut_off_turn_is_no_query(query_turn: QueryTurn, removed_ending: str) -> None:
    """
    The first query is complete, but the model wanted to ask more.
    """
    text = query_turn.to_text().removesuffix(removed_ending)

    assert QueryTurn.read_text(text=text) == MalformedToolCall(tool_call_text=text)
