"""
Planning an instruction with a language model that looks up the world.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from cramspeech.inference.conversation import (
    PlanningConversation,
    QueryExchange,
    QueryTurn,
)
from cramspeech.inference.exceptions import MalformedToolCall
from cramspeech.inference.turn_grammar import TurnGrammar
from cramspeech.inference.world_querying_plan_model import WorldQueryingPlanModel
from cramspeech.planning_core.eql import EqlQuery, WorldQueryEngine
from cramspeech.planning_core.exceptions import MalformedPlanStatement
from cramspeech.planning_core.plan_language import (
    CommandPlan,
    InstructionPlan,
    NavigateToLocationStep,
    PickUpStep,
)
from cramspeech.planning_core.world import (
    ObjectNode,
    PlaceNode,
    RoomKind,
    RoomNode,
    WorldGraph,
    WorldSnapshot,
)

from ..dataset.language_model_stand_ins import LanguageModelWritingTextsInTurn


# %% world and turns
@pytest.fixture
def snapshot() -> WorldSnapshot:
    """
    :return: A kitchen with a table that holds an apple, seen from the bedroom.
    """
    return WorldSnapshot(
        world_graph=WorldGraph(
            rooms=(
                RoomNode(identifier="kitchen_1", kind=RoomKind.KITCHEN),
                RoomNode(identifier="bedroom_1", kind=RoomKind.BEDROOM),
            ),
            places=(
                PlaceNode(
                    identifier="table_1", label="table", room_identifier="kitchen_1"
                ),
            ),
            objects=(
                ObjectNode(
                    identifier="apple_1", label="apple", place_identifier="table_1"
                ),
            ),
        ),
        robot_location="bedroom_1",
    )


@pytest.fixture
def query_turn() -> QueryTurn:
    """
    :return: A turn that looks for the apple.
    """
    return QueryTurn(
        queries=(EqlQuery(eql="an(entity(item).where(contains(item.names, 'apple')))"),)
    )


@pytest.fixture
def plan() -> InstructionPlan:
    """
    :return: The plan that takes the apple.
    """
    return InstructionPlan(
        commands=(
            CommandPlan(
                steps=(
                    NavigateToLocationStep(location="table_1"),
                    PickUpStep(object_name="apple_1"),
                )
            ),
        )
    )


def create_plan_model(*, texts: list[str]) -> WorldQueryingPlanModel:
    """
    :param texts: What the language model writes, one text per turn.
    :return: A plan model that needs no model file.
    """
    plan_model = WorldQueryingPlanModel(model_path=Path("plan_model.gguf"))
    plan_model.language_model = LanguageModelWritingTextsInTurn(texts=texts)
    return plan_model


# %% plans
def test_model_queries_the_world_and_then_plans(
    snapshot: WorldSnapshot, query_turn: QueryTurn, plan: InstructionPlan
) -> None:
    """
    The answer to a query is in the prompt of the next turn, and the turn with the plan
    ends the conversation.
    """
    plan_model = create_plan_model(texts=[query_turn.to_text(), plan.to_python_text()])

    written_plan = plan_model.plan_instruction(
        instruction="Take the apple.", snapshot=snapshot
    )

    [query] = query_turn.queries
    first_prompt = PlanningConversation(
        instruction="Take the apple.", robot_location="bedroom_1"
    )
    second_prompt = first_prompt.append(
        exchange=QueryExchange(
            turn=query_turn,
            answers=(WorldQueryEngine(snapshot=snapshot).answer_query(query=query),),
        )
    )
    assert written_plan == plan
    assert plan_model.language_model.prompts == [
        first_prompt.to_prompt(),
        second_prompt.to_prompt(),
    ]


def test_plan_may_only_name_what_the_answers_have_shown(
    snapshot: WorldSnapshot,
    query_turn: QueryTurn,
    plan: InstructionPlan,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """
    In the first turn the model knows only where the robot is, and in the last one that
    it may take, it has to give the plan.
    """
    grammars = []
    monkeypatch.setattr(
        "cramspeech.inference.world_querying_plan_model.LlamaGrammar.from_string",
        lambda text, verbose: grammars.append(text),
    )
    plan_model = create_plan_model(texts=[query_turn.to_text(), plan.to_python_text()])
    plan_model.maximum_query_turn_count = 1

    plan_model.plan_instruction(instruction="Take the apple.", snapshot=snapshot)

    assert grammars == [
        TurnGrammar(location_identifiers=frozenset({"bedroom_1"})).to_gbnf_text(),
        TurnGrammar(
            location_identifiers=frozenset({"bedroom_1", "kitchen_1", "table_1"}),
            allows_queries=False,
        ).to_gbnf_text(),
    ]


# %% turns that are cut off
def test_plan_that_is_cut_off_is_an_error(
    snapshot: WorldSnapshot, plan: InstructionPlan
) -> None:
    """
    A step without its end is no step, so there is no plan to carry out.
    """
    text = plan.to_python_text().removesuffix('")')
    plan_model = create_plan_model(texts=[text])

    error = plan_model.plan_instruction(
        instruction="Take the apple.", snapshot=snapshot
    )

    assert error == MalformedPlanStatement(statement_text=text.splitlines()[-1])


def test_query_that_is_cut_off_is_an_error(
    snapshot: WorldSnapshot, query_turn: QueryTurn
) -> None:
    """
    The model gets no answer to a query it did not finish.
    """
    text = query_turn.to_text().removesuffix(QueryTurn.call_end)
    plan_model = create_plan_model(texts=[text])

    error = plan_model.plan_instruction(
        instruction="Take the apple.", snapshot=snapshot
    )

    assert error == MalformedToolCall(tool_call_text=text)
