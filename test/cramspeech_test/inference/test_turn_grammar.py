"""
What a plan model may write in one turn.
"""

from __future__ import annotations

import re
from dataclasses import replace
from random import Random

import pytest
from cramspeech.inference.conversation import QueryTurn, ToolCallField, ToolName
from cramspeech.inference.named_world import NamedWorld, PlaceCapability
from cramspeech.inference.resource_files import InferenceResourcePath
from cramspeech.inference.turn_grammar import TurnGrammar
from cramspeech.planning_core.eql import (
    AnswerText,
    EqlQuery,
    QueryVariable,
    WorldQueryEngine,
)
from cramspeech.planning_core.exceptions import MalformedPlanStatement
from cramspeech.planning_core.plan_language import (
    CommandPlan,
    FindObjectStep,
    FindOutStep,
    InstructionPlan,
    NavigateToLocationStep,
    ObjectSuperlative,
    PersonFeature,
    PlanKeyword,
    PlanStep,
    SayStep,
    SayToken,
)
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Vector3Dimensional,
)
from semantic_digital_twin.robots.minimal_robot import MinimalRobot
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Apple,
    Door,
    Floor,
    Fridge,
    Handle,
    Kitchen,
)
from semantic_digital_twin.specifications.connections import (
    ScrewAxisConnectionSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import ScrewAxisConnection
from semantic_digital_twin.world_description.degree_of_freedom import (
    DegreeOfFreedomLimits,
)
from semantic_digital_twin.world_description.geometry import Scale

from ..dataset.byte_language_model import ByteLanguageModel
from ..planning_core.test_plan_language import steps_by_line


# %% grammar
@pytest.fixture(scope="module")
def language_model() -> ByteLanguageModel:
    """
    :return: What tells whether a grammar allows a text.
    """
    return ByteLanguageModel()


@pytest.fixture
def grammar() -> TurnGrammar:
    """
    :return: The grammar of a turn that has seen every location :func:`steps_by_line`
        names.
    """
    return TurnGrammar(
        location_identifiers=frozenset(
            {"kitchen_1", "bedroom_1", "fridge_1", "table_1"}
        )
    )


@pytest.fixture
def named_world() -> NamedWorld:
    """
    :return: A kitchen with an open fridge that holds an apple.
    """
    world = World.create_with_root_body(root_body_name="root")
    floor = Floor.create_with_new_body_in_world(
        name="kitchen_floor",
        world=world,
        world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            z=-0.05, reference_frame=world.root
        ),
        scale=Scale(x=4.0, y=4.0, z=0.1),
    )
    with world.modify_world():
        world.add_semantic_annotation(semantic_annotation=Kitchen(floor=floor))
    base = BodySpecification(
        name="robot_base",
        parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=-1.0, z=0.1, reference_frame=world.root
        ),
    ).spawn(world=world)
    MinimalRobot.from_branch_in_world(branch_root=base)
    fridge = Fridge.create_with_new_body_in_world(
        name="fridge",
        world=world,
        world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            z=0.5, reference_frame=world.root
        ),
        scale=Scale(x=0.6, y=0.6, z=1.0),
    )
    door = Door.create_with_new_body_in_world(
        name="fridge_door",
        world=world,
        world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=0.32, z=0.5, reference_frame=world.root
        ),
        scale=Scale(x=0.04, y=0.6, z=1.0),
    )
    handle = Handle.create_with_new_body_in_world(
        name="fridge_handle",
        world=world,
        world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=0.36, y=0.2, z=0.5, reference_frame=world.root
        ),
        scale=Scale(x=0.04, y=0.04, z=0.15),
    )
    with world.modify_world():
        door.add(part=handle)
        door.mount_on_movable_joint(
            connection_specification=ScrewAxisConnectionSpecification(
                screw_axis=ScrewAxisConnection.create_revolute_screw_axis(
                    axis=Vector3Dimensional.Z()
                ),
                dof_limits=DegreeOfFreedomLimits.from_position_range_and_speed(
                    lower_position=0.0, upper_position=1.5, maximum_speed=1.0
                ),
            )
        )
        fridge.add(part=door)
    door.movable_joint.position = door.movable_joint.dof.limits.upper.position
    Apple.create_with_new_body_in_world(
        name="apple",
        world=world,
        world_root_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            z=0.5, reference_frame=world.root
        ),
        scale=Scale(x=0.08, y=0.08, z=0.08),
    )
    return NamedWorld(world=world)


def read_prompt_queries() -> list[str]:
    """
    :return: The example queries of the planning prompt.
    """
    lines = InferenceResourcePath.PLANNING_PROMPT.read_text().splitlines()
    return [line.split(": ", 1)[1] for line in lines if line.startswith("- ")]


# %% plans
@pytest.mark.parametrize(
    "step",
    [
        *steps_by_line().values(),
        *(SayStep(text=token) for token in SayToken),
        *(
            FindObjectStep(object_name="Anna's cup", superlative=superlative)
            for superlative in ObjectSuperlative
        ),
        *(FindOutStep(person="alice", feature=feature) for feature in PersonFeature),
    ],
    ids=PlanStep.render_call,
)
def test_every_step_may_be_written(
    language_model: ByteLanguageModel, grammar: TurnGrammar, step: PlanStep
) -> None:
    """
    The model can use the whole plan language, optional arguments and every member of
    its vocabularies included.
    """
    assert language_model.may_write(
        grammar_text=grammar.to_gbnf_text(), text=step.render_call()
    )


def test_a_plan_may_have_several_commands_and_steps(
    language_model: ByteLanguageModel, grammar: TurnGrammar
) -> None:
    """
    The steps of every command stand together, as the plan language writes them.
    """
    command = CommandPlan(steps=tuple(steps_by_line().values())[:3])
    plan = InstructionPlan(commands=(command, command))

    assert language_model.may_write(
        grammar_text=grammar.to_gbnf_text(), text=plan.to_python_text()
    )


@pytest.mark.parametrize(
    "text",
    [
        "",
        'dance(person="alice")',
        "answer_question()",
        'find(object="")',
        'say(text="")',
        'say(text=" ")',
        'find(object="\\t ")',
        'say(text="There are <result> apples")',
        'say(text="<count>")',
        'find(object="apple", superlative="fastest")',
        'find_out(person="alice", feature="age")',
        'find(object="red\tapple")',
        "find(object='apple')",
        'find(object="apple"',
        'find(object="apple") now',
        'place(object="apple_1",location="table_1")',
        'place(location="table_1", object="apple_1")',
        'find(object="apple"), pick_up(object="apple")',
        'find(object="apple")\n\n\nfind(object="apple")',
    ],
)
def test_what_is_no_plan_cannot_be_written(
    language_model: ByteLanguageModel, grammar: TurnGrammar, text: str
) -> None:
    """
    The grammar refuses what the plan language refuses.
    """
    plan = InstructionPlan.read_python_text(text=text)

    assert type(plan) is MalformedPlanStatement
    assert not language_model.may_write(grammar_text=grammar.to_gbnf_text(), text=text)


@pytest.mark.parametrize(
    ("step", "keyword"),
    [
        (step, keyword)
        for step in steps_by_line().values()
        for keyword in sorted(step.required_keywords())
    ],
)
def test_a_required_argument_cannot_be_left_out(
    language_model: ByteLanguageModel,
    grammar: TurnGrammar,
    step: PlanStep,
    keyword: PlanKeyword,
) -> None:
    """
    A plan without a required argument would be unreadable.
    """
    shortened = replace(step, **{step.keyword_fields()[keyword].name: None})

    assert not language_model.may_write(
        grammar_text=grammar.to_gbnf_text(), text=shortened.render_call()
    )


def test_half_a_character_cannot_be_written(
    language_model: ByteLanguageModel, grammar: TurnGrammar
) -> None:
    """
    JSON can escape one half of a surrogate pair, which no file and no speaker takes.
    """
    text = r'find(object="\ud83d")'

    assert not language_model.may_write(grammar_text=grammar.to_gbnf_text(), text=text)


# %% locations
@pytest.mark.parametrize(
    ("step", "keyword"),
    [
        (step, keyword)
        for step in steps_by_line().values()
        for keyword in (PlanKeyword.LOCATION, PlanKeyword.DESTINATION)
        if keyword in step.keyword_fields()
    ],
)
def test_a_location_no_answer_has_shown_cannot_be_written(
    language_model: ByteLanguageModel,
    grammar: TurnGrammar,
    step: PlanStep,
    keyword: PlanKeyword,
) -> None:
    """
    No step takes a room or place the model has made up.
    """
    made_up = replace(step, **{step.keyword_fields()[keyword].name: "garden_1"})

    assert not language_model.may_write(
        grammar_text=grammar.to_gbnf_text(), text=made_up.render_call()
    )


@pytest.mark.parametrize(
    "identifier",
    ["Küche_2", 'the "big" table', "back\\slash", "line\nfeed", "<sofa>", "Anna's 🛏"],
)
def test_a_location_may_have_any_name(
    language_model: ByteLanguageModel, identifier: str
) -> None:
    """
    The names come from the world, which may use every character.
    """
    grammar = TurnGrammar(location_identifiers=frozenset({identifier}))
    step = NavigateToLocationStep(location=identifier)

    assert language_model.may_write(
        grammar_text=grammar.to_gbnf_text(), text=step.render_call()
    )


# %% queries
@pytest.mark.parametrize(
    "query_text",
    [
        *read_prompt_queries(),
        *(
            f"an(entity(place).where(contains(place.capabilities, '{capability}')))"
            for capability in PlaceCapability
        ),
        "an(entity(place))",
        "an(entity(item))",
        "an(entity(room).where(not_(contains(room.names, 'Küche 2'))))",
        "an(entity(place).where(or_(place.is_open == True, place.is_open != False)))",
        "an(entity(item).where(and_(contains(item.place.names, 'fridge'), "
        "contains(item.room.names, 'kitchen'), item.place.is_open == True)))",
        "an(entity(item).where(not_(contains(item.place.capabilities, 'openable'))))",
    ],
)
def test_every_kind_of_query_may_be_asked(
    language_model: ByteLanguageModel, grammar: TurnGrammar, query_text: str
) -> None:
    """
    The model can use every part of the query language, alone and next to another query.
    """
    query = EqlQuery(query_text=query_text)
    turn = QueryTurn(queries=(query, query))

    assert language_model.may_write(
        grammar_text=grammar.to_gbnf_text(), text=turn.to_text()
    )


@pytest.mark.parametrize(
    "query_text",
    [
        "",
        "an(entity(person))",
        "an(entity(room, place))",
        "an(entity(item)",
        "an(entity(item).where())",
        "an(entity(item).where(contains(place.names, 'apple')))",
        "an(entity(item).where(contains(item.capabilities, 'openable')))",
        "an(entity(place).where(contains(place.capabilities, 'flying')))",
        "an(entity(item).where(contains(item.place.capabilities, 'flying')))",
        "an(entity(place).where(place.is_open == 'yes'))",
        "an(entity(item).where(item.place.is_open == None))",
        "an(entity(place).where(place.is_open))",
        "an(entity(room).where(and_(contains(room.names, 'kitchen'))))",
        "an(entity(place).where(or_(place.is_open == True)))",
        "an(entity(item).where(and_(contains(item.names, 'apple'))))",
        "an(entity(place).where(place.__class__ == True))",
    ],
)
def test_a_query_the_world_does_not_understand_cannot_be_asked(
    language_model: ByteLanguageModel, grammar: TurnGrammar, query_text: str
) -> None:
    """
    A query is answered without a check, so the grammar has to hold the model to it.
    """
    turn = QueryTurn(queries=(EqlQuery(query_text=query_text),))

    assert not language_model.may_write(
        grammar_text=grammar.to_gbnf_text(), text=turn.to_text()
    )


@pytest.mark.parametrize("word", ["", "Anna's", 'the "big" one', "back\\slash", "a\nb"])
def test_a_word_cannot_end_its_query(
    language_model: ByteLanguageModel, grammar: TurnGrammar, word: str
) -> None:
    """
    The words come from what the operator says, which may hold a quote.
    """
    query = EqlQuery(
        query_text=f"an(entity(item).where(contains(item.names, '{word}')))"
    )

    assert not language_model.may_write(
        grammar_text=grammar.to_gbnf_text(), text=QueryTurn(queries=(query,)).to_text()
    )


# %% whole turns
@pytest.mark.parametrize("allows_queries", [True, False])
def test_only_a_turn_that_allows_queries_may_be_one(
    language_model: ByteLanguageModel, grammar: TurnGrammar, allows_queries: bool
) -> None:
    """
    A plan is possible in every turn, also in the first and in the last one.
    """
    grammar_text = replace(grammar, allows_queries=allows_queries).to_gbnf_text()
    query_turn = QueryTurn(queries=(EqlQuery(query_text=read_prompt_queries()[0]),))
    [plan_text, *_] = steps_by_line()

    assert language_model.may_write(grammar_text=grammar_text, text=plan_text)
    assert allows_queries == language_model.may_write(
        grammar_text=grammar_text, text=query_turn.to_text()
    )


@pytest.mark.parametrize(
    ("part", "separator", "maximum_count"),
    [
        pytest.param('find(object="apple")', "\n", 16, id="steps"),
        pytest.param('find(object="apple")', "\n\n", 3, id="commands"),
        pytest.param(
            QueryTurn(queries=(EqlQuery(query_text="an(entity(room))"),)).to_text(),
            "\n",
            4,
            id="queries",
        ),
    ],
)
def test_a_turn_cannot_repeat_itself_without_end(
    language_model: ByteLanguageModel,
    grammar: TurnGrammar,
    part: str,
    separator: str,
    maximum_count: int,
) -> None:
    """
    A model that repeats itself has to stop at some point.
    """
    grammar_text = grammar.to_gbnf_text()
    longest_text = separator.join([part] * maximum_count)

    assert language_model.may_write(grammar_text=grammar_text, text=longest_text)
    assert not language_model.may_write(
        grammar_text=grammar_text, text=f"{longest_text}{separator}{part}"
    )


@pytest.mark.parametrize("variable", QueryVariable)
@pytest.mark.parametrize(
    ("beginning", "end", "maximum_count"),
    [
        pytest.param("", "", 4, id="where"),
        pytest.param("and_(", ")", 3, id="and"),
        pytest.param("or_(", ")", 3, id="or"),
    ],
)
def test_a_query_cannot_repeat_itself_without_end(
    language_model: ByteLanguageModel,
    grammar: TurnGrammar,
    variable: QueryVariable,
    beginning: str,
    end: str,
    maximum_count: int,
) -> None:
    """
    The conditions of a query are limited too, whatever it asks for.
    """
    conditions = [f"contains({variable}.names, 'apple')"] * (maximum_count + 1)
    [longest_text, too_long_text] = [
        QueryTurn(
            queries=(
                EqlQuery(
                    query_text=f"an(entity({variable}).where("
                    f"{beginning}{', '.join(conditions[:count])}{end}))"
                ),
            )
        ).to_text()
        for count in (maximum_count, maximum_count + 1)
    ]
    grammar_text = grammar.to_gbnf_text()

    assert language_model.may_write(grammar_text=grammar_text, text=longest_text)
    assert not language_model.may_write(grammar_text=grammar_text, text=too_long_text)


def test_whatever_plan_is_written_can_be_read(
    language_model: ByteLanguageModel, grammar: TurnGrammar
) -> None:
    """
    Every text of the grammar is a plan, and the plan is written as the same text.
    """
    random = Random(0)
    grammar_text = replace(grammar, allows_queries=False).to_gbnf_text()
    texts = [
        language_model.write_random_text(
            grammar_text=grammar_text, beginning="", random=random
        )
        for _ in range(100)
    ]

    plans = [InstructionPlan.read_python_text(text=text) for text in texts]

    assert [type(plan) for plan in plans] == [InstructionPlan] * len(texts)
    assert [plan.to_python_text() for plan in plans] == texts


def test_whatever_query_is_written_can_be_answered(
    language_model: ByteLanguageModel, grammar: TurnGrammar, named_world: NamedWorld
) -> None:
    """
    Every turn that starts like a query is read back as its queries, and the world has
    an answer to each of them.
    """
    random = Random(0)
    engine = WorldQueryEngine(named_world=named_world)
    texts = [
        language_model.write_random_text(
            grammar_text=grammar.to_gbnf_text(),
            beginning=QueryTurn.call_start,
            random=random,
        )
        for _ in range(100)
    ]

    turns = [QueryTurn.read_text(text=text) for text in texts]
    answers = [
        engine.answer_query(query=query) for turn in turns for query in turn.queries
    ]

    assert [turn.to_text() for turn in turns] == texts
    assert {answer.splitlines()[0] for answer in answers} == {
        AnswerText.NO_MATCHES,
        "kitchen_1: floor_1",
        "kitchen_1: floor_1, fridge_1 [open]",
        "kitchen_1: floor_1, fridge_1 [open] (apple_1)",
        "kitchen_1: fridge_1 [open] (apple_1)",
    }


# %% planning prompt
def test_the_prompt_names_the_tool_and_every_capability() -> None:
    """
    The model learns only from the prompt what it can call and ask for.
    """
    prompt = InferenceResourcePath.PLANNING_PROMPT.read_text()

    assert f"{ToolName.QUERY_WORLD} takes one argument, {ToolCallField.EQL}," in prompt
    assert f"Capabilities: {', '.join(PlaceCapability)}." in prompt


def test_the_world_answers_the_examples_of_the_prompt(named_world: NamedWorld) -> None:
    """
    The kitchen has an apple and no table, and its fridge is not closed.
    """
    engine = WorldQueryEngine(named_world=named_world)

    answers = [
        engine.answer_query(query=EqlQuery(query_text=query_text))
        for query_text in read_prompt_queries()
    ]

    assert answers == [
        "kitchen_1: fridge_1 [open] (apple_1)",
        AnswerText.NO_MATCHES,
        AnswerText.NO_MATCHES,
        "kitchen_1: floor_1, fridge_1 [open]",
    ]


def test_the_world_knows_every_field_the_prompt_names(named_world: NamedWorld) -> None:
    """
    The prompt lists the fields as ``room has names``.
    """
    prompt = InferenceResourcePath.PLANNING_PROMPT.read_text()
    engine = WorldQueryEngine(named_world=named_world)
    fields = [
        f"{variable}.{field_name}"
        for variable, names in re.findall(
            rf"({'|'.join(QueryVariable)}) has ([a-z_, ]+)\.", prompt
        )
        for field_name in names.split(", ")
    ]

    answers = [
        engine.answer_query(
            query=EqlQuery(
                query_text=f"an(entity({field.split('.')[0]}).where({field} == {field}))"
            )
        )
        for field in fields
    ]

    assert len(fields) == 8
    assert AnswerText.NO_MATCHES not in answers
