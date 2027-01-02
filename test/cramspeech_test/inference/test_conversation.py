"""
Writing the conversation of a plan model and reading its queries.
"""

from __future__ import annotations

import pytest
from cramspeech.inference.conversation import (
    PlanningConversation,
    QueryExchange,
    QueryTurn,
)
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
            EqlQuery(query_text="an(entity(item).where(contains(item.names, 'milk')))"),
            EqlQuery(query_text="an(entity(room))"),
        )
    )


def test_prompt_holds_the_instruction_the_queries_and_their_answers(
    query_turn: QueryTurn,
) -> None:
    """
    The model understands only the chat format it was trained on, tag for tag.
    """
    conversation = PlanningConversation(
        instruction="Bring me the milk.",
        robot_location="living_room_1",
        exchanges=(
            QueryExchange(
                turn=query_turn,
                answers=("kitchen_1: table_1 (milk_1)", "kitchen_1: table_1"),
            ),
        ),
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
