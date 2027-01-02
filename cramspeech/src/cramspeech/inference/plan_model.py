"""
Turning a spoken instruction into a plan with a language model that looks up the world
over several turns.
"""

from __future__ import annotations

from dataclasses import dataclass, replace

from llama_cpp import LlamaGrammar
from typing_extensions import TYPE_CHECKING

from cramspeech.inference.conversation import (
    ChatMarkup,
    PlanningConversation,
    QueryExchange,
    QueryTurn,
)
from cramspeech.inference.exceptions import OverlongConversation, UnfinishedTurn
from cramspeech.inference.language_model import GrammarConstrainedModel
from cramspeech.inference.turn_grammar import TurnGrammar
from cramspeech.planning_core.eql import WorldQueryEngine
from cramspeech.planning_core.plan_language import InstructionPlan

if TYPE_CHECKING:
    from cramspeech.inference.named_world import NamedWorld
    from cramspeech.planning_core.exceptions import PlanLanguageError


# %% plan model
@dataclass(kw_only=True)
class PlanModel(GrammarConstrainedModel):
    """
    Turns a spoken instruction into a plan with a trained language model in GGUF format,
    which looks up every room and place before the plan names it.
    """

    context_token_count: int = 8192
    """
    The most tokens the whole conversation may hold.
    """

    maximum_query_turn_count: int = 8
    """
    How many turns may query the world before the model has to give the plan.
    """

    def plan_instruction(
        self, *, instruction: str, named_world: NamedWorld
    ) -> InstructionPlan | PlanLanguageError:
        """
        :param instruction: The spoken instruction.
        :param named_world: The live CRAM world adapter when the instruction is given.
        :return: The plan, or why there is none: a turn of the model that is neither a
            query nor a plan, such as one cut off at :attr:`maximum_output_token_count`,
            or a conversation that grows longer than :attr:`context_token_count`.
        """
        engine = WorldQueryEngine(named_world=named_world)
        conversation = PlanningConversation(
            instruction=instruction,
            robot_location=named_world.get_robot_room_identifier(),
        )
        while isinstance(
            turn := self.write_turn(conversation=conversation, engine=engine), QueryTurn
        ):
            exchange = QueryExchange(
                turn=turn,
                answers=tuple(
                    engine.answer_query(query=query) for query in turn.queries
                ),
            )
            conversation = replace(
                conversation, exchanges=(*conversation.exchanges, exchange)
            )
        return turn

    def write_turn(
        self, *, conversation: PlanningConversation, engine: WorldQueryEngine
    ) -> QueryTurn | InstructionPlan | PlanLanguageError:
        """
        :param conversation: The conversation so far.
        :param engine: What answered its queries.
        :return: The next turn of the model, which is no query once
            :attr:`maximum_query_turn_count` is reached, or why there is none.
        """
        prompt = conversation.to_prompt()
        if not self.fits_into_context(prompt=prompt):
            return OverlongConversation(context_token_count=self.context_token_count)
        grammar = TurnGrammar(
            location_identifiers=frozenset(engine.revealed_location_identifiers),
            allows_queries=len(conversation.exchanges) < self.maximum_query_turn_count,
        )
        answer = self.complete(
            prompt=prompt,
            grammar=LlamaGrammar.from_string(grammar.to_gbnf_text(), verbose=False),
        )
        if answer.is_cut_off:
            return UnfinishedTurn(turn_text=answer.text)
        if answer.text.startswith(ChatMarkup.TOOL_CALL_START):
            return QueryTurn.read_text(text=answer.text)
        return InstructionPlan.read_python_text(text=answer.text)
