"""
Stand-ins for the language models of the plan and introduction models, so tests run
without a model file.
"""

from __future__ import annotations

# %% Imports
from dataclasses import dataclass, field

from cramspeech.inference.language_model import CompletionKey, FinishReason
from krrood.patterns.called_positionally import called_positionally
from llama_cpp import LlamaGrammar
from typing_extensions import Any


# %% Language model
@dataclass(kw_only=True)
class LanguageModelWritingTextsInTurn:
    """
    Takes the place of :class:`llama_cpp.Llama`: writes the next of a list of texts for
    each prompt, and keeps every prompt and grammar.
    """

    texts: list[str]
    """
    What the model writes, one text per prompt, in prompt order.
    """

    finish_reason: FinishReason = FinishReason.STOP
    """
    Why the model stops writing each of :attr:`texts`.
    """

    prompts: list[str] = field(default_factory=list)
    """
    The prompt of each :meth:`create_completion` call, in call order.
    """

    grammars: list[LlamaGrammar] = field(default_factory=list)
    """
    The grammar of each :meth:`create_completion` call, in call order.
    """

    @called_positionally
    def tokenize(self, text: bytes, *, special: bool) -> list[int]:
        """
        :return: One token per byte of the text.
        """
        return list(text)

    @called_positionally
    def create_completion(
        self, prompt: str, *, grammar: LlamaGrammar, **settings: Any
    ) -> dict[str, Any]:
        """
        :return: The next of :attr:`texts` as the one choice of a completion, in the
            shape llama.cpp returns it.
        """
        text = self.texts[len(self.prompts)]
        self.prompts.append(prompt)
        self.grammars.append(grammar)
        choice = {
            CompletionKey.TEXT: text,
            CompletionKey.FINISH_REASON: self.finish_reason,
        }
        return {CompletionKey.CHOICES: [choice]}
