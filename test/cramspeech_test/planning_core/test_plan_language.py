"""
Writing plans as text and reading them back.
"""

from __future__ import annotations

import sys

import pytest
from cramspeech.planning_core.exceptions import (
    MalformedPlanStatement,
    PlanStatementFlaw,
)
from cramspeech.planning_core.plan_language import (
    AnswerQuestionStep,
    CloseStep,
    CommandPlan,
    CountObjectsStep,
    CountPeopleStep,
    FindObjectStep,
    FindOutStep,
    FindPersonStep,
    FollowStep,
    GiveStep,
    GuideStep,
    InstructionPlan,
    NavigateToLocationStep,
    NavigateToPersonStep,
    ObjectSuperlative,
    OpenStep,
    PersonFeature,
    PersonReference,
    PickUpStep,
    PlaceStep,
    PlanAction,
    PlanStep,
    SayStep,
    SayToken,
)
from krrood.patterns.specificity_ranking import concrete_subclasses


# %% steps
def steps_by_line() -> dict[str, PlanStep]:
    """
    :return: Lines of plan text with the step each one calls, at least one per step
        class.
    """
    return {
        'navigate(location="fridge_1")': NavigateToLocationStep(location="fridge_1"),
        'navigate(person="operator")': NavigateToPersonStep(
            person=PersonReference.OPERATOR.value
        ),
        'open(location="fridge_1")': OpenStep(location="fridge_1"),
        'close(location="fridge_1")': CloseStep(location="fridge_1"),
        'find(object="apple")': FindObjectStep(object_name="apple"),
        'find(object="apple", superlative="biggest")': FindObjectStep(
            object_name="apple", superlative=ObjectSuperlative.BIGGEST
        ),
        'find(person="waving person")': FindPersonStep(person="waving person"),
        'pick_up(object="apple_1")': PickUpStep(object_name="apple_1"),
        'place(object="apple_1", location="table_1")': PlaceStep(
            object_name="apple_1", location="table_1"
        ),
        'give(object="apple_1", person="operator")': GiveStep(
            object_name="apple_1", person="operator"
        ),
        'count(object="mug")': CountObjectsStep(object_name="mug"),
        'count(person="sitting persons")': CountPeopleStep(person="sitting persons"),
        'find_out(person="alice", feature="pose")': FindOutStep(
            person="alice", feature=PersonFeature.POSE
        ),
        'say(text="Do you like tea?")': SayStep(text="Do you like tea?"),
        'say(text="<not_found>")': SayStep(text=SayToken.NOT_FOUND),
        'say(text="<cannot_do>")': SayStep(text=SayToken.CANNOT_DO),
        'answer_question(person="alice")': AnswerQuestionStep(person="alice"),
        'follow(person="person")': FollowStep(person=PersonReference.ANYBODY.value),
        'follow(person="alice", destination="kitchen_1")': FollowStep(
            person="alice", destination="kitchen_1"
        ),
        'guide(person="alice", destination="bedroom_1")': GuideStep(
            person="alice", destination="bedroom_1"
        ),
    }


@pytest.mark.parametrize(
    ("line", "step"),
    [
        *steps_by_line().items(),
        *(
            (SayStep(text=token).render_call(), SayStep(text=token))
            for token in SayToken
        ),
        (
            'find(object="apple", superlative="thinnest")',
            FindObjectStep(object_name="apple", superlative=ObjectSuperlative.THINNEST),
        ),
        (
            'find_out(person="alice", feature="clothing")',
            FindOutStep(person="alice", feature=PersonFeature.CLOTHING),
        ),
    ],
)
def test_a_step_is_written_as_its_line_and_read_back_from_it(
    line: str, step: PlanStep
) -> None:
    """
    A step and its line of plan text stand for each other, although two steps may share
    an action name.

    The representations are compared because they also show whether a value is a member
    of its vocabulary, which equality to the same text does not.
    """
    parsed = PlanStep.read_call(line=line)

    assert step.render_call() == line
    assert repr(parsed) == repr(step)


def test_every_action_and_every_step_class_has_a_line() -> None:
    """
    No action is without a step that calls it, and no step class is missing from
    :func:`steps_by_line`.
    """
    steps = steps_by_line().values()

    assert {step.action_name for step in steps} == set(PlanAction)
    assert {type(step) for step in steps} == set(concrete_subclasses(PlanStep))


# %% lines that call no step
@pytest.mark.parametrize(
    ("line", "flaw"),
    [
        ('dance(location="kitchen_1")', PlanStatementFlaw.UNKNOWN_CALL),
        ('place(location="table_1", object="apple_1")', PlanStatementFlaw.UNKNOWN_CALL),
        ("answer_question()", PlanStatementFlaw.NO_CALL),
        ('give(object="apple_1")', PlanStatementFlaw.WRONG_KEYWORDS),
        ('find(person="alice", object="cup")', PlanStatementFlaw.WRONG_KEYWORDS),
        (
            'navigate(location="kitchen_1", object="apple_1")',
            PlanStatementFlaw.WRONG_KEYWORDS,
        ),
        (
            'navigate(location="kitchen_1", location="bedroom_1")',
            PlanStatementFlaw.WRONG_KEYWORDS,
        ),
        ('navigate(person="")', PlanStatementFlaw.NO_CALL),
        ('say(text="")', PlanStatementFlaw.NO_CALL),
        ('say(text=" ")', PlanStatementFlaw.BLANK_VALUE),
        ('pick_up(object="\\t ")', PlanStatementFlaw.BLANK_VALUE),
        ('find(object="apple", superlative="fastest")', PlanStatementFlaw.UNKNOWN_WORD),
        ('say(text="<count>")', PlanStatementFlaw.UNKNOWN_WORD),
        ('say(text="<the time>")', PlanStatementFlaw.UNKNOWN_WORD),
        ('say(text="There are <result> apples")', PlanStatementFlaw.UNKNOWN_WORD),
        ('say(text="result>")', PlanStatementFlaw.UNKNOWN_WORD),
        ('say(text="<result")', PlanStatementFlaw.UNKNOWN_WORD),
        ('place(object="apple_1",location="table_1")', PlanStatementFlaw.NO_CALL),
        ("navigate(location=kitchen_1)", PlanStatementFlaw.NO_CALL),
        ("navigate(location='kitchen_1')", PlanStatementFlaw.NO_CALL),
        ('navigate(location="kitchen\t1")', PlanStatementFlaw.NO_CALL),
        ('navigate(location="kitchen_1"', PlanStatementFlaw.NO_CALL),
        ('navigate(location="kitchen_1") trailing', PlanStatementFlaw.NO_CALL),
    ],
)
def test_a_line_that_calls_no_step_is_rejected(
    line: str, flaw: PlanStatementFlaw
) -> None:
    """
    A line outside the plan language is read as an error that says what is wrong.
    """
    error = PlanStep.read_call(line=line)

    assert error == MalformedPlanStatement(statement_text=line, flaw=flaw)
    assert flaw in error.error_message()


# %% steps built in code
@pytest.mark.parametrize(
    ("step_type", "values", "flaw"),
    [
        (SayStep, {"text": ""}, PlanStatementFlaw.BLANK_VALUE),
        (NavigateToPersonStep, {"person": " "}, PlanStatementFlaw.BLANK_VALUE),
        (SayStep, {"text": "I saw <count> cups"}, PlanStatementFlaw.UNKNOWN_WORD),
        (
            FindObjectStep,
            {"object_name": "cup", "superlative": "fastest"},
            PlanStatementFlaw.UNKNOWN_WORD,
        ),
    ],
)
def test_a_step_that_could_not_be_read_back_is_refused(
    step_type: type[PlanStep], values: dict[str, str], flaw: PlanStatementFlaw
) -> None:
    """
    A step built in code follows the same rules as one that is read, so its line can
    always be read again.
    """
    with pytest.raises(MalformedPlanStatement) as raised:
        step_type(**values)

    assert raised.value.flaw is flaw


# %% plans
def test_commands_are_separated_by_a_blank_line() -> None:
    """
    The steps of a command stand on lines of their own, and a blank line starts the next
    command.
    """
    fetch = CommandPlan(
        steps=(
            NavigateToLocationStep(location="table_1"),
            PickUpStep(object_name="apple_1"),
        )
    )
    answer = CommandPlan(steps=(AnswerQuestionStep(person="alice"),))
    plan = InstructionPlan(commands=(fetch, answer))

    assert plan.to_python_text() == (
        'navigate(location="table_1")\n'
        'pick_up(object="apple_1")\n'
        "\n"
        'answer_question(person="alice")'
    )
    assert InstructionPlan.read_python_text(text=plan.to_python_text()) == plan


def test_a_final_line_feed_does_not_change_the_plan() -> None:
    """
    A text that ends its last line like any other line writes the same plan.
    """
    line = 'navigate(location="kitchen_1")'

    assert InstructionPlan.read_python_text(
        text=f"{line}\n"
    ) == InstructionPlan.read_python_text(text=line)


def test_every_character_in_a_value_is_read_back() -> None:
    """
    A value may hold any Unicode character, quotes and line separators included, without
    ending its line or its command.
    """
    characters = "".join(map(chr, range(sys.maxunicode + 1)))
    step = FindObjectStep(object_name=characters)
    command = CommandPlan(steps=(step, step))
    plan = InstructionPlan(commands=(command, command))

    assert InstructionPlan.read_python_text(text=plan.to_python_text()) == plan


@pytest.mark.parametrize(
    ("text", "unreadable_line", "flaw"),
    [
        pytest.param("", "", PlanStatementFlaw.NO_CALL, id="no text"),
        pytest.param(
            'navigate(location="kitchen_1")\n\n',
            "",
            PlanStatementFlaw.NO_CALL,
            id="command without steps",
        ),
        pytest.param(
            'navigate(location="kitchen_1")\ndance(person="alice")\nsing()',
            'dance(person="alice")',
            PlanStatementFlaw.UNKNOWN_CALL,
            id="lines that call no step",
        ),
    ],
)
def test_text_that_is_no_plan_is_read_as_its_error(
    text: str, unreadable_line: str, flaw: PlanStatementFlaw
) -> None:
    """
    Text that is no plan is read as the error of its first unreadable part.
    """
    error = MalformedPlanStatement(statement_text=unreadable_line, flaw=flaw)

    assert InstructionPlan.read_python_text(text=text) == error
