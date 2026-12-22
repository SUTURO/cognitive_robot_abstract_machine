"""
The plan language: one Python call per line, with double-quoted keyword
arguments, and a blank line between the commands of one instruction.
"""

from __future__ import annotations

import json
import re
from abc import ABC, abstractmethod
from dataclasses import MISSING, Field, asdict, dataclass, fields
from enum import StrEnum

from krrood.patterns.caching import memoize
from krrood.patterns.classproperty import classproperty
from krrood.utils import recursive_subclasses
from typing_extensions import Any, Self

from cramspeech.planning_core.exceptions import (
    MalformedPlanStatement,
    PlanLanguageError,
    UnknownPlanStep,
)


# %% vocabulary
class PlanAction(StrEnum):
    """
    The names of the actions a plan calls.
    """

    NAVIGATE = "navigate"
    """
    Drive to a location or to a person.
    """

    OPEN = "open"
    """
    Open a closed container.
    """

    CLOSE = "close"
    """
    Close an open container.
    """

    FIND = "find"
    """
    Look for a matching object or person at the current location.
    """

    PICK_UP = "pick_up"
    """
    Take an object into the hand.
    """

    PLACE = "place"
    """
    Set the held object down on or in a location.
    """

    GIVE = "give"
    """
    Hand the held object to a person.
    """

    COUNT = "count"
    """
    Count matching objects or people at the current location.
    """

    FIND_OUT = "find_out"
    """
    Observe or ask a feature of a person at the current location.
    """

    SAY = "say"
    """
    Say a text, or a placeholder of :class:`SayToken`, out loud.
    """

    ANSWER_QUESTION = "answer_question"
    """
    Listen to a question of a person and answer it.
    """

    FOLLOW = "follow"
    """
    Walk behind a person.
    """

    GUIDE = "guide"
    """
    Escort a person to a destination location.
    """


class PlanKeyword(StrEnum):
    """
    The keyword arguments of a plan call.
    """

    LOCATION = "location"
    """
    The room or place a step acts on.
    """

    PERSON = "person"
    """
    The person or spoken person description a step acts on.
    """

    OBJECT = "object"
    """
    The object a step acts on.
    """

    SUPERLATIVE = "superlative"
    """
    The comparison attribute selecting one matching object.
    """

    FEATURE = "feature"
    """
    The person attribute to find out.
    """

    TEXT = "text"
    """
    The text or placeholder to say out loud.
    """

    DESTINATION = "destination"
    """
    The target location for following or guiding a person.
    """


class ObjectSuperlative(StrEnum):
    """
    The comparison attributes supported by object search.
    """

    BIGGEST = "biggest"
    """
    Select the largest matching object.
    """

    LARGEST = "largest"
    """
    Select the largest matching object.
    """

    SMALLEST = "smallest"
    """
    Select the smallest matching object.
    """

    HEAVIEST = "heaviest"
    """
    Select the heaviest matching object.
    """

    LIGHTEST = "lightest"
    """
    Select the lightest matching object.
    """

    THINNEST = "thinnest"
    """
    Select the thinnest matching object.
    """


class PersonFeature(StrEnum):
    """
    The person attributes that :class:`FindOutStep` can inspect or ask.
    """

    NAME = "name"
    """
    The person's name.
    """

    POSE = "pose"
    """
    The person's posture.
    """

    GESTURE = "gesture"
    """
    The person's gesture.
    """

    CLOTHING = "clothing"
    """
    The person's clothing description.
    """


class SayToken(StrEnum):
    """
    The placeholders the robot fills in when it speaks.
    """

    RESULT = "<result>"
    """
    The result stored by the preceding perception or count step.
    """

    GREETING = "<greeting>"
    """
    A greeting spoken by the robot.
    """

    TIME = "<time>"
    """
    The current time of day.
    """

    TODAY = "<today>"
    """
    Today's date.
    """

    TOMORROW = "<tomorrow>"
    """
    Tomorrow's date.
    """

    ABOUT_MYSELF = "<about_myself>"
    """
    A short self-introduction of the robot.
    """

    TEAM_NAME = "<team_name>"
    """
    The name of the robot's team.
    """

    TEAM_COUNTRY = "<team_country>"
    """
    The home country of the robot's team.
    """

    TEAM_AFFILIATION = "<team_affiliation>"
    """
    The affiliation of the robot's team.
    """

    WEEKDAY = "<weekday>"
    """
    The current day of the week.
    """

    DAY_OF_MONTH = "<day_of_month>"
    """
    The current day of the month.
    """

    NOT_FOUND = "<not_found>"
    """
    The message that the robot did not find the object or person it was asked for.
    """

    CANNOT_DO = "<cannot_do>"
    """
    The message that the robot is unable to do what it was asked for.
    """


class PlanCallPart(StrEnum):
    """
    The parts of a line of plan text, as the groups of the patterns that read it.
    """

    ACTION = "action"
    """
    The name of the called action.
    """

    ARGUMENTS = "arguments"
    """
    Every keyword argument between the parentheses.
    """

    KEYWORD = "keyword"
    """
    The keyword of one argument.
    """

    VALUE = "value"
    """
    The quoted value of one argument.
    """


# %% steps
@dataclass(frozen=True, kw_only=True)
class PlanStep(ABC):
    """
    One call of the plan language.

    A subclass names its action and declares one string field per keyword argument, in
    the order the call writes them.
    """

    @classproperty
    @abstractmethod
    def action_name(cls) -> PlanAction:
        """
        The action this step calls.
        """

    @staticmethod
    def keyword_of_field(*, field_name: str) -> PlanKeyword:
        """
        :param field_name: The name of a field of a step.
        :return: The keyword the field is written with: the field name without the suffix
            that keeps the object of a step from hiding the builtin ``object``.
        """
        return PlanKeyword(field_name.removesuffix("_name"))

    @classproperty
    @memoize
    def closed_keyword_enums(cls) -> dict[PlanKeyword, type[StrEnum]]:
        """
        Closed enum types that restrict valid string values for their keywords.
        """
        return {
            PlanKeyword.SUPERLATIVE: ObjectSuperlative,
            PlanKeyword.FEATURE: PersonFeature,
        }

    @classmethod
    def keyword_fields(cls) -> dict[PlanKeyword, Field[Any]]:
        """
        :return: The dataclass fields keyed by their plan keyword, in call order.
        """
        return {
            cls.keyword_of_field(field_name=step_field.name): step_field
            for step_field in fields(cls)
        }

    @classmethod
    def required_keywords(cls) -> frozenset[PlanKeyword]:
        """
        :return: The keywords every call of this step writes.
        """
        return frozenset(
            keyword
            for keyword, step_field in cls.keyword_fields().items()
            if step_field.default is MISSING and step_field.default_factory is MISSING
        )

    @classmethod
    def coerce_keyword_value(cls, *, keyword: PlanKeyword, value: str) -> str:
        """
        :param keyword: The keyword argument being parsed.
        :param value: The raw string value from the call.
        :return: The matching enum member or raw string value.
        :raises ValueError: If the keyword does not take the value.
        """
        if keyword in cls.closed_keyword_enums:
            enum_type = cls.closed_keyword_enums[keyword]
            return enum_type(value)
        if keyword is PlanKeyword.TEXT and value in SayToken:
            return SayToken(value)
        return value

    @classproperty
    @memoize
    def parse_table(cls) -> dict[tuple[PlanAction, PlanKeyword], type[PlanStep]]:
        """
        Every step class by the action it calls and its first keyword, which together
        tell the steps of one action apart.
        """
        return {
            (
                step_class.action_name,
                next(iter(step_class.keyword_fields())),
            ): step_class
            for step_class in recursive_subclasses(PlanStep)
        }

    @classmethod
    def from_keyword_arguments(
        cls, *, keyword_arguments: dict[PlanKeyword, str]
    ) -> Self:
        """
        :param keyword_arguments: The value of each keyword of the call.
        :return: The step with these arguments.
        :raises ValueError: If a keyword does not take its value.
        """
        fields_by_keyword = cls.keyword_fields()
        return cls(
            **{
                fields_by_keyword[keyword].name: cls.coerce_keyword_value(
                    keyword=keyword, value=value
                )
                for keyword, value in keyword_arguments.items()
            }
        )

    def keyword_arguments(self) -> dict[PlanKeyword, str]:
        """
        :return: The keyword arguments this step has a value for, in call order.
        """
        return {
            self.keyword_of_field(field_name=name): value
            for name, value in asdict(self).items()
            if value is not None
        }

    def render_call(self) -> str:
        """
        :return: The call as one line of plan text.
        """
        arguments = ", ".join(
            f"{keyword.value}={json.dumps(value, ensure_ascii=False)}"
            for keyword, value in self.keyword_arguments().items()
        )
        return f"{self.action_name.value}({arguments})"

    @classproperty
    def quoted_value_pattern(cls) -> str:
        """
        A regular expression for an argument value as :meth:`render_call` writes it: a
        double-quoted JSON string.
        """
        return r'"(?:[^"\\\x00-\x1f]|\\["\\bfnrt]|\\u[0-9a-fA-F]{4})*"'

    @classproperty
    @memoize
    def argument_pattern(cls) -> re.Pattern[str]:
        """
        One keyword argument of a call.
        """
        return re.compile(
            rf"(?P<{PlanCallPart.KEYWORD}>\w+)="
            rf"(?P<{PlanCallPart.VALUE}>{cls.quoted_value_pattern})"
        )

    @classproperty
    @memoize
    def call_pattern(cls) -> re.Pattern[str]:
        """
        One line of plan text: a call with at least one keyword argument.
        """
        argument = rf"\w+={cls.quoted_value_pattern}"
        return re.compile(
            rf"(?P<{PlanCallPart.ACTION}>\w+)"
            rf"\((?P<{PlanCallPart.ARGUMENTS}>{argument}(?:, {argument})*)\)"
        )

    @classmethod
    def read_call(cls, *, line: str) -> PlanStep | PlanLanguageError:
        """
        :param line: One line of plan text.
        :return: The step it calls, or why it calls none.
        """
        call = cls.call_pattern.fullmatch(line)
        if call is None:
            return MalformedPlanStatement(statement_text=line)
        arguments = list(cls.argument_pattern.finditer(call[PlanCallPart.ARGUMENTS]))
        action_name = call[PlanCallPart.ACTION]
        if action_name not in PlanAction:
            return UnknownPlanStep(
                action_name=action_name,
                first_keyword=arguments[0][PlanCallPart.KEYWORD],
            )
        if not all(
            argument[PlanCallPart.KEYWORD] in PlanKeyword for argument in arguments
        ):
            return MalformedPlanStatement(statement_text=line)
        keyword_arguments = {
            PlanKeyword(argument[PlanCallPart.KEYWORD]): json.loads(
                argument[PlanCallPart.VALUE]
            )
            for argument in arguments
        }
        if len(keyword_arguments) != len(arguments):
            return MalformedPlanStatement(statement_text=line)
        key = (PlanAction(action_name), next(iter(keyword_arguments)))
        if key not in PlanStep.parse_table:
            return UnknownPlanStep(action_name=action_name, first_keyword=key[1].value)
        step_class = PlanStep.parse_table[key]
        has_its_keywords = (
            step_class.required_keywords()
            <= set(keyword_arguments)
            <= set(step_class.keyword_fields())
        )
        if not has_its_keywords or any(
            keyword in cls.closed_keyword_enums
            and value not in cls.closed_keyword_enums[keyword]
            or keyword is PlanKeyword.TEXT
            and value not in SayToken
            and re.search("[<>]", value)
            for keyword, value in keyword_arguments.items()
        ):
            return MalformedPlanStatement(statement_text=line)
        return step_class.from_keyword_arguments(keyword_arguments=keyword_arguments)


@dataclass(frozen=True, kw_only=True)
class NavigateToLocationStep(PlanStep):
    """
    Drive to a room or a place.
    """

    location: str
    """
    The identifier of the room or place.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.NAVIGATE


@dataclass(frozen=True, kw_only=True)
class NavigateToPersonStep(PlanStep):
    """
    Drive to where a person is.
    """

    person: str
    """
    The name of the person.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.NAVIGATE


@dataclass(frozen=True, kw_only=True)
class OpenStep(PlanStep):
    """
    Open a closed container the robot stands at.
    """

    location: str
    """
    The identifier of the openable place.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.OPEN


@dataclass(frozen=True, kw_only=True)
class CloseStep(PlanStep):
    """
    Close an open container the robot stands at.
    """

    location: str
    """
    The identifier of the openable place.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.CLOSE


@dataclass(frozen=True, kw_only=True)
class FindObjectStep(PlanStep):
    """
    Find a matching object at the robot's current location.
    """

    object_name: str
    """
    The object label, identifier, or spoken description to search for.
    """

    superlative: ObjectSuperlative | None = None
    """
    The optional superlative narrowing multiple matching objects.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.FIND


@dataclass(frozen=True, kw_only=True)
class FindPersonStep(PlanStep):
    """
    Find a matching person at the robot's current location.
    """

    person: str
    """
    The person name or spoken descriptor to search for.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.FIND


@dataclass(frozen=True, kw_only=True)
class PickUpStep(PlanStep):
    """
    Take an object from the place the robot stands at.
    """

    object_name: str
    """
    The identifier of the object, or the words it was looked for by.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.PICK_UP


@dataclass(frozen=True, kw_only=True)
class PlaceStep(PlanStep):
    """
    Place the held object onto or into the place the robot stands at.
    """

    object_name: str
    """
    The identifier of the held object, or the words it was looked for by.
    """

    location: str
    """
    The identifier of the destination place.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.PLACE


@dataclass(frozen=True, kw_only=True)
class GiveStep(PlanStep):
    """
    Hand the held object to a person the robot stands next to.
    """

    object_name: str
    """
    The identifier of the held object, or the words it was looked for by.
    """

    person: str
    """
    The name of the person who receives it, or the words they were looked for by.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.GIVE


@dataclass(frozen=True, kw_only=True)
class CountObjectsStep(PlanStep):
    """
    Count matching objects at the robot's current location.
    """

    object_name: str
    """
    The object label or category phrase to count.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.COUNT


@dataclass(frozen=True, kw_only=True)
class CountPeopleStep(PlanStep):
    """
    Count matching people at the robot's current location.
    """

    person: str
    """
    The spoken descriptor of people to count.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.COUNT


@dataclass(frozen=True, kw_only=True)
class FindOutStep(PlanStep):
    """
    Inspect or ask a feature of a person at the robot's current location.
    """

    person: str
    """
    The name of the person, or the words they were looked for by.
    """

    feature: PersonFeature
    """
    The feature to inspect or ask for.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.FIND_OUT


@dataclass(frozen=True, kw_only=True)
class SayStep(PlanStep):
    """
    Say a text, or a placeholder of :class:`SayToken`, out loud.
    """

    text: SayToken | str
    """
    The text or placeholder to say. Only a placeholder holds angle brackets.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.SAY


@dataclass(frozen=True, kw_only=True)
class AnswerQuestionStep(PlanStep):
    """
    Listen to a question of a person the robot stands next to and answer it.
    """

    person: str
    """
    The name of the person who asks, or the words they were looked for by.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.ANSWER_QUESTION


@dataclass(frozen=True, kw_only=True)
class FollowStep(PlanStep):
    """
    Follow a person from the robot's current location.
    """

    person: str
    """
    The name of the person to follow, or the words they were looked for by.
    """

    destination: str | None = None
    """
    The optional location identifier where following ends.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.FOLLOW


@dataclass(frozen=True, kw_only=True)
class GuideStep(PlanStep):
    """
    Guide a person from the robot's current location to a destination.
    """

    person: str
    """
    The name of the person to guide, or the words they were looked for by.
    """

    destination: str
    """
    The identifier of the room or place to escort the person to.
    """

    @classproperty
    def action_name(cls) -> PlanAction:
        return PlanAction.GUIDE


# %% plans
@dataclass(frozen=True, kw_only=True)
class CommandPlan:
    """
    The steps that carry out one command of an instruction.
    """

    steps: tuple[PlanStep, ...]
    """
    The steps in the order the robot carries them out, at least one.
    """

    def to_python_text(self) -> str:
        """
        :return: The steps, one call per line.
        """
        return "\n".join(step.render_call() for step in self.steps)

    @classmethod
    def read_python_text(cls, *, text: str) -> CommandPlan | PlanLanguageError:
        """
        :param text: One call per line, the lines separated by a line feed only, so a
            value may hold any other line separator. A final line feed is ignored.
        :return: The plan the text writes, or why the text is no command plan.
        """
        lines = text.removesuffix("\n").split("\n")
        if any(not line.strip() for line in lines):
            return MalformedPlanStatement(statement_text=text)
        steps = [PlanStep.read_call(line=line) for line in lines]
        error = PlanLanguageError.find_first(parts=steps)
        if error is not None:
            return error
        return cls(steps=tuple(steps))


@dataclass(frozen=True, kw_only=True)
class InstructionPlan:
    """
    The plan for a whole spoken instruction, one command plan per command.
    """

    commands: tuple[CommandPlan, ...]
    """
    The plans of the commands in the order they are spoken, at least one.
    """

    def to_python_text(self) -> str:
        """
        :return: The command plans, separated by a blank line.
        """
        return "\n\n".join(command.to_python_text() for command in self.commands)

    @classmethod
    def read_python_text(cls, *, text: str) -> InstructionPlan | PlanLanguageError:
        """
        :param text: Command plans separated by a blank line.
        :return: The plan the text writes, or why the text is no plan.
        """
        commands = [
            CommandPlan.read_python_text(text=command_text)
            for command_text in text.split("\n\n")
        ]
        error = PlanLanguageError.find_first(parts=commands)
        if error is not None:
            return error
        return cls(commands=tuple(commands))
