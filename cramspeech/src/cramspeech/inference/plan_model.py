"""
Turning a spoken instruction into plans with a trained language model, held to the plan
format by a grammar.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from functools import cached_property

from krrood.patterns.classproperty import classproperty
from llama_cpp import LlamaGrammar

from cramspeech.inference.language_model import GrammarConstrainedModel
from cramspeech.inference.plan import InstructionPlans
from cramspeech.inference.resource_files import InferenceResourcePath


# %% Plan model
@dataclass(kw_only=True)
class PlanModel(GrammarConstrainedModel):
    """
    Turns a spoken instruction into plans with a trained language model in GGUF format.
    """

    @classproperty
    def prompt_template(cls) -> str:
        """
        :return: The text the model continues: the instruction as the user's turn in the
            chat format of Qwen, without a system message, as in training.
        """
        return "<|im_start|>user\n{instruction}<|im_end|>\n<|im_start|>assistant\n"

    @cached_property
    def grammar(self) -> LlamaGrammar:
        """
        :return: The grammar that holds the model to the plan format.
        """
        return LlamaGrammar.from_file(InferenceResourcePath.PLAN_GRAMMAR, verbose=False)

    def write_plans(self, *, instruction: str) -> InstructionPlans:
        """
        :param instruction: The spoken instruction.
        :return: One plan per task of the instruction.
        :raises json.JSONDecodeError: If the output reached
            :attr:`maximum_output_token_count`, so the plan JSON is cut off.
        """
        answer = self.complete(
            prompt=self.prompt_template.format(instruction=instruction),
            grammar=self.grammar,
        )
        return InstructionPlans.from_json(payload=json.loads(answer.text))
