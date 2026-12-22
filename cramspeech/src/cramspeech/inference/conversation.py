"""
The conversation of a plan model in the chat format of Qwen: an instruction, then the
queries the model asks about the world and their answers.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, replace
from enum import StrEnum

from krrood.patterns.classproperty import classproperty
from typing_extensions import Self

from cramspeech.inference.exceptions import MalformedToolCall
from cramspeech.inference.resource_files import InferenceResourcePath
from cramspeech.planning_core.eql import EqlQuery


# %% vocabulary
class ChatRole(StrEnum):
    """
    Who writes a message of a conversation.
    """

    SYSTEM = "system"
    """
    The instructions in front of the conversation.
    """

    USER = "user"
    """
    The operator who gives the instruction, and the tool whose answers come back.
    """

    ASSISTANT = "assistant"
    """
    The plan model.
    """


class ChatMarkup(StrEnum):
    """
    The tags that mark the messages of a conversation and the parts of a message.
    """

    MESSAGE_START = "<|im_start|>"
    """
    Opens a message, followed by its role.
    """

    MESSAGE_END = "<|im_end|>"
    """
    Closes a message.
    """

    TOOL_CALL_START = "<tool_call>"
    """
    Opens one tool call.
    """

    TOOL_CALL_END = "</tool_call>"
    """
    Closes one tool call.
    """

    TOOL_RESPONSE_START = "<tool_response>"
    """
    Opens the answer to one tool call.
    """

    TOOL_RESPONSE_END = "</tool_response>"
    """
    Closes the answer to one tool call.
    """


class ToolName(StrEnum):
    """
    The tools the model can call.
    """

    QUERY_WORLD = "query_world"
    """
    Answers a query about the rooms, places and objects of the world.
    """


class ToolCallField(StrEnum):
    """
    The keys of the JSON object of one tool call.
    """

    NAME = "name"
    """
    The called tool.
    """

    ARGUMENTS = "arguments"
    """
    The arguments of the call, by name.
    """

    EQL = "eql"
    """
    The only argument of the world query tool, a query of the entity query language.
    """


# %% turns of the model
@dataclass(frozen=True, kw_only=True)
class QueryTurn:
    """
    A turn that calls the world query tool, once per query.
    """

    queries: tuple[EqlQuery, ...]
    """
    The queries in the order the model asks them.
    """

    @classproperty
    def call_start(cls) -> str:
        """
        What a call of the world query tool writes in front of its query.
        """
        return (
            f'{ChatMarkup.TOOL_CALL_START}\n{{"{ToolCallField.NAME}": "{ToolName.QUERY_WORLD}", '
            f'"{ToolCallField.ARGUMENTS}": {{"{ToolCallField.EQL}": "'
        )

    @classproperty
    def call_end(cls) -> str:
        """
        What a call of the world query tool writes after its query.
        """
        return f'"}}}}\n{ChatMarkup.TOOL_CALL_END}'

    def to_text(self) -> str:
        """
        :return: The turn as the model writes it, one call per query.
        """
        return "\n".join(
            f"{self.call_start}{query.eql}{self.call_end}" for query in self.queries
        )

    @classmethod
    def read_text(cls, *, text: str) -> Self | MalformedToolCall:
        """
        :param text: A turn as the model wrote it.
        :return: The turn, or why the text is no calls of the world query tool.
        """
        call = (
            rf"{re.escape(cls.call_start)}"
            rf'(?P<{ToolCallField.EQL}>[^"\\\n]*)'
            rf"{re.escape(cls.call_end)}"
        )
        queries = tuple(
            EqlQuery(eql=match[ToolCallField.EQL]) for match in re.finditer(call, text)
        )
        turn = cls(queries=queries)
        if not queries or turn.to_text() != text:
            return MalformedToolCall(tool_call_text=text)
        return turn


@dataclass(frozen=True, kw_only=True)
class QueryExchange:
    """
    A turn of queries and the answers that come back to it.
    """

    turn: QueryTurn
    """
    The queries of the model.
    """

    answers: tuple[str, ...]
    """
    The answer to each query, in the order of the queries.
    """


# %% conversation
@dataclass(frozen=True, kw_only=True)
class PlanningConversation:
    """
    What a plan model knows when it writes its next turn.
    """

    instruction: str
    """
    What the operator says.
    """

    robot_location: str
    """
    The room or place the robot stands at when the instruction is given.
    """

    exchanges: tuple[QueryExchange, ...] = ()
    """
    The queries so far and their answers, in order.
    """

    def append(self, *, exchange: QueryExchange) -> Self:
        """
        :param exchange: The next turn of queries and its answers.
        :return: This conversation, continued by the exchange.
        """
        return replace(self, exchanges=(*self.exchanges, exchange))

    def to_prompt(self) -> str:
        """
        :return: Every message so far and the opening of the next turn of the model.
        """
        messages = [
            self.render_message(
                role=ChatRole.SYSTEM,
                text=InferenceResourcePath.PLANNING_PROMPT.read_text().strip(),
            ),
            self.render_message(
                role=ChatRole.USER,
                text=f"Robot location: {self.robot_location}\n{self.instruction}",
            ),
        ]
        for exchange in self.exchanges:
            answers = "\n".join(
                f"{ChatMarkup.TOOL_RESPONSE_START}\n{answer}\n"
                f"{ChatMarkup.TOOL_RESPONSE_END}"
                for answer in exchange.answers
            )
            messages += [
                self.render_message(
                    role=ChatRole.ASSISTANT, text=exchange.turn.to_text()
                ),
                self.render_message(role=ChatRole.USER, text=answers),
            ]
        return f"{''.join(messages)}{ChatMarkup.MESSAGE_START}{ChatRole.ASSISTANT}\n"

    @staticmethod
    def render_message(*, role: ChatRole, text: str) -> str:
        """
        :param role: Who writes the message.
        :param text: What the message says.
        :return: The message with its tags and a final line feed.
        """
        return f"{ChatMarkup.MESSAGE_START}{role}\n{text}{ChatMarkup.MESSAGE_END}\n"
