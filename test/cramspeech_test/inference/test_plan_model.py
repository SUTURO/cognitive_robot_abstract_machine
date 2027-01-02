"""
Planning an instruction with a language model that looks up the world.
"""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import pytest
from cramspeech.inference.conversation import (
    PlanningConversation,
    QueryExchange,
    QueryTurn,
)
from cramspeech.inference.exceptions import OverlongConversation, UnfinishedTurn
from cramspeech.inference.language_model import FinishReason
from cramspeech.inference.named_world import NamedWorld
from cramspeech.inference.plan_model import PlanModel
from cramspeech.inference.turn_grammar import TurnGrammar
from cramspeech.planning_core.eql import EqlQuery, WorldQueryEngine
from cramspeech.planning_core.plan_language import (
    CommandPlan,
    InstructionPlan,
    NavigateToLocationStep,
    PickUpStep,
)
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.robots.minimal_robot import MinimalRobot
from semantic_digital_twin.semantic_annotations.mixins import HasRootBody
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Apple,
    Bedroom,
    Floor,
    Kitchen,
    Room,
    Table,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.geometry import Scale

from ..dataset.language_model_stand_ins import LanguageModelWritingTextsInTurn


# %% world and turns
def add_box[TItem: HasRootBody](
    *,
    world: World,
    item_class: type[TItem],
    name: str,
    center: tuple[float, float, float],
    size: tuple[float, float, float],
) -> TItem:
    """
    Create a box-shaped annotation in ``world`` at ``center`` with ``size``.
    """
    return item_class.create_with_new_body_in_world(
        name=name,
        world=world,
        world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=center[0], y=center[1], z=center[2], reference_frame=world.root
        ),
        scale=Scale(x=size[0], y=size[1], z=size[2]),
    )


def add_room(*, world: World, room_class: type[Room], center_x: float) -> Room:
    """
    Add a room annotation with a square floor centered at ``center_x``.
    """
    floor = add_box(
        world=world,
        item_class=Floor,
        name=f"{room_class.__name__.lower()}_floor",
        center=(center_x, 0.0, -0.05),
        size=(4.0, 4.0, 0.1),
    )
    room = room_class(floor=floor)
    with world.modify_world():
        world.add_semantic_annotation(semantic_annotation=room)
    return room


@pytest.fixture
def named_world() -> NamedWorld:
    """
    :return: A kitchen with a table that holds an apple, seen from the bedroom.
    """
    world = World.create_with_root_body(root_body_name="root")
    add_room(world=world, room_class=Kitchen, center_x=0.0)
    add_room(world=world, room_class=Bedroom, center_x=6.0)
    base = BodySpecification(
        name="robot_base",
        parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=6.0, y=0.0, z=0.1, reference_frame=world.root
        ),
    ).spawn(world=world)
    MinimalRobot.from_branch_in_world(branch_root=base)
    add_box(
        world=world,
        item_class=Table,
        name="table",
        center=(0.0, 0.0, 0.25),
        size=(0.8, 0.6, 0.5),
    )
    add_box(
        world=world,
        item_class=Apple,
        name="apple",
        center=(0.0, 0.0, 0.55),
        size=(0.08, 0.08, 0.1),
    )
    return NamedWorld(world=world)


@pytest.fixture
def query_turn() -> QueryTurn:
    """
    :return: A turn that looks for the apple.
    """
    return QueryTurn(
        queries=(
            EqlQuery(
                query_text="an(entity(item).where(contains(item.names, 'apple')))"
            ),
        )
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


def create_plan_model(*, texts: list[str]) -> PlanModel:
    """
    :param texts: What the language model writes, one text per turn.
    :return: A plan model that needs no model file.
    """
    plan_model = PlanModel(model_path=Path("plan_model.gguf"))
    plan_model.language_model = LanguageModelWritingTextsInTurn(texts=texts)
    return plan_model


# %% plans
def test_model_queries_the_world_and_then_plans(
    named_world: NamedWorld, query_turn: QueryTurn, plan: InstructionPlan
) -> None:
    """
    The answer to a query is in the prompt of the next turn, and the turn with the plan
    ends the conversation.
    """
    plan_model = create_plan_model(texts=[query_turn.to_text(), plan.to_python_text()])

    written_plan = plan_model.plan_instruction(
        instruction="Take the apple.", named_world=named_world
    )

    [query] = query_turn.queries
    first_prompt = PlanningConversation(
        instruction="Take the apple.", robot_location="bedroom_1"
    )
    exchange = QueryExchange(
        turn=query_turn,
        answers=(WorldQueryEngine(named_world=named_world).answer_query(query=query),),
    )
    second_prompt = replace(first_prompt, exchanges=(exchange,))
    assert written_plan == plan
    assert plan_model.language_model.prompts == [
        first_prompt.to_prompt(),
        second_prompt.to_prompt(),
    ]


@pytest.fixture
def grammar_texts(monkeypatch: pytest.MonkeyPatch) -> None:
    """
    Hand the language model the text of each grammar, which two grammars are compared
    by.
    """
    monkeypatch.setattr(
        "cramspeech.inference.plan_model.LlamaGrammar.from_string",
        lambda text, verbose: text,
    )


@pytest.mark.usefixtures("grammar_texts")
def test_plan_may_only_name_what_the_answers_have_shown(
    named_world: NamedWorld, query_turn: QueryTurn, plan: InstructionPlan
) -> None:
    """
    In the first turn the model knows only where the robot is.
    """
    plan_model = create_plan_model(texts=[query_turn.to_text(), plan.to_python_text()])

    plan_model.plan_instruction(instruction="Take the apple.", named_world=named_world)

    assert plan_model.language_model.grammars == [
        TurnGrammar(location_identifiers=frozenset({"bedroom_1"})).to_gbnf_text(),
        TurnGrammar(
            location_identifiers=frozenset({"bedroom_1", "kitchen_1", "table_1"})
        ).to_gbnf_text(),
    ]


@pytest.mark.usefixtures("grammar_texts")
def test_model_has_to_plan_after_its_last_turn_of_queries(
    named_world: NamedWorld, query_turn: QueryTurn, plan: InstructionPlan
) -> None:
    """
    The robot does not wait forever for a model that only asks.
    """
    locations = frozenset({"bedroom_1", "kitchen_1", "table_1"})
    plan_model = create_plan_model(
        texts=[query_turn.to_text(), query_turn.to_text(), plan.to_python_text()]
    )
    plan_model.maximum_query_turn_count = 2

    written_plan = plan_model.plan_instruction(
        instruction="Take the apple.", named_world=named_world
    )

    [_, second_grammar, last_grammar] = plan_model.language_model.grammars
    assert written_plan == plan
    assert second_grammar == TurnGrammar(location_identifiers=locations).to_gbnf_text()
    assert last_grammar == (
        TurnGrammar(location_identifiers=locations, allows_queries=False).to_gbnf_text()
    )


def test_each_instruction_starts_a_new_conversation(
    named_world: NamedWorld, query_turn: QueryTurn, plan: InstructionPlan
) -> None:
    """
    What the model has asked for one instruction is not in the prompt of the next.
    """
    texts = [query_turn.to_text(), plan.to_python_text()]
    plan_model = create_plan_model(texts=[*texts, *texts])

    for _ in range(2):
        plan_model.plan_instruction(
            instruction="Take the apple.", named_world=named_world
        )

    prompts = plan_model.language_model.prompts
    assert prompts[:2] == prompts[2:]


# %% turns that are cut off
@pytest.mark.parametrize(
    "text",
    [
        'navigate(location="table_1")',
        'navigate(location="table_1")\npick_up(object="app',
        f"{QueryTurn.call_start}an(entity(room",
    ],
    ids=["plan between two steps", "plan inside a step", "query"],
)
def test_turn_that_is_cut_off_is_an_error(named_world: NamedWorld, text: str) -> None:
    """
    The model wanted to write more, so even a text that reads as a plan is none.
    """
    plan_model = create_plan_model(texts=[text])
    plan_model.language_model.finish_reason = FinishReason.LENGTH

    error = plan_model.plan_instruction(
        instruction="Take the apple.", named_world=named_world
    )

    assert error == UnfinishedTurn(turn_text=text)


# %% conversations that are too long
def test_conversation_that_outgrows_the_context_is_an_error(
    named_world: NamedWorld, query_turn: QueryTurn, plan: InstructionPlan
) -> None:
    """
    The first turn still fits, but not the one that would follow the answer to it.
    """
    plan_model = create_plan_model(texts=[query_turn.to_text(), plan.to_python_text()])
    first_prompt = PlanningConversation(
        instruction="Take the apple.",
        robot_location=named_world.get_robot_room_identifier(),
    ).to_prompt()
    plan_model.context_token_count = len(first_prompt.encode()) + 1

    error = plan_model.plan_instruction(
        instruction="Take the apple.", named_world=named_world
    )

    assert error == OverlongConversation(
        context_token_count=plan_model.context_token_count
    )
    assert plan_model.language_model.prompts == [first_prompt]
