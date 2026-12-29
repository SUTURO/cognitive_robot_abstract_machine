"""
Running a language model in GGUF format with llama.cpp, its output held to a format by a
grammar.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum, StrEnum
from functools import cached_property
from pathlib import Path

from krrood.patterns.classproperty import classproperty
from llama_cpp import Llama, LlamaGrammar
from typing_extensions import Any


# %% Completions
class CompletionKey(StrEnum):
    """
    The keys of a completion as llama.cpp returns it.
    """

    CHOICES = "choices"
    """
    The generated alternatives, of which a model here asks for one.
    """

    TEXT = "text"
    """
    What the model wrote, without the prompt.
    """

    FINISH_REASON = "finish_reason"
    """
    Why the model stopped writing.
    """


class FinishReason(StrEnum):
    """
    Why llama.cpp stopped writing a completion.
    """

    STOP = "stop"
    """
    The model finished its text.
    """

    LENGTH = "length"
    """
    The model ran out of tokens before its text was complete.
    """


@dataclass(kw_only=True)
class ModelAnswer:
    """
    What the language model wrote for one prompt.
    """

    text: str
    """
    The text the model wrote, in the format its grammar allows.
    """

    is_cut_off: bool
    """
    Whether the model ran out of tokens before its text was complete.
    """

    @classmethod
    def from_json(cls, *, payload: dict[str, Any]) -> ModelAnswer:
        """
        :param payload: The model's completion with one choice, as llama.cpp returns it.
        :return: The answer the completion holds.
        """
        [choice] = payload[CompletionKey.CHOICES]
        return cls(
            text=choice[CompletionKey.TEXT],
            is_cut_off=choice[CompletionKey.FINISH_REASON] == FinishReason.LENGTH,
        )


# %% Compute device
class ComputeDevice(IntEnum):
    """
    Where the language model runs, as the number of its layers llama.cpp moves to the
    graphics card.
    """

    GPU = -1
    """
    Every layer on the graphics card, or on the CPU where llama.cpp was built without
    graphics card support.
    """

    CPU = 0
    """
    Every layer on the CPU.
    """


# %% Grammar constrained model
@dataclass(kw_only=True)
class GrammarConstrainedModel:
    """
    A language model in GGUF format that writes only what a grammar allows, always the
    same text for the same prompt.
    """

    model_path: Path
    """
    The GGUF file of the model.
    """

    device: ComputeDevice = ComputeDevice.GPU
    """
    Where the model runs.
    """

    context_token_count: int = 2048
    """
    The most tokens the prompt and the output may hold together.
    """

    maximum_output_token_count: int = 1024
    """
    The most tokens the model writes for one prompt.
    """

    @classproperty
    def greedy_temperature(cls) -> float:
        """
        :return: The sampling temperature that always takes the likeliest token, so a
            prompt always gives the same answer.
        """
        return 0.0

    @classproperty
    def no_repetition_penalty(cls) -> float:
        """
        :return: The repetition penalty that leaves the token scores unchanged, since an
            answer repeats the words of the prompt on purpose.
        """
        return 1.0

    @cached_property
    def language_model(self) -> Llama:
        """
        :return: The loaded model.
        """
        return Llama(
            model_path=str(self.model_path),
            n_gpu_layers=self.device,
            n_ctx=self.context_token_count,
            verbose=False,
        )

    def fits_into_context(self, *, prompt: str) -> bool:
        """
        :param prompt: The text the model is to continue.
        :return: Whether the model can read all of it and still write something.
        """
        tokens = self.language_model.tokenize(prompt.encode(), special=True)
        return len(tokens) < self.context_token_count

    def complete(self, *, prompt: str, grammar: LlamaGrammar) -> ModelAnswer:
        """
        :param prompt: The text the model continues.
        :param grammar: The format the answer is held to.
        :return: What the model wrote after the prompt, at most
            :attr:`maximum_output_token_count` tokens.
        """
        completion = self.language_model.create_completion(
            prompt,
            max_tokens=self.maximum_output_token_count,
            temperature=self.greedy_temperature,
            repeat_penalty=self.no_repetition_penalty,
            grammar=grammar,
        )
        return ModelAnswer.from_json(payload=completion)
