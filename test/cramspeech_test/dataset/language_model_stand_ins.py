"""
Stand-ins for the language models of the plan and introduction models, so tests run
without a model file.
"""

from __future__ import annotations

# %% Imports
from dataclasses import dataclass, field

from cramspeech.inference.language_model import CompletionKey
from krrood.patterns.called_positionally import called_positionally
from typing_extensions import Any


# %% Language model
@dataclass(kw_only=True)
class LanguageModelWritingText:
    """
    Takes the place of :class:`llama_cpp.Llama`: writes the same text for every prompt.
    """

    text: str
    """
    What the model writes.
    """

    completion_settings: list[dict[str, Any]] = field(default_factory=list)
    """
    The keyword arguments of each :meth:`create_completion` call, in call order.
    """

    @called_positionally
    def create_completion(self, prompt: str, **settings: Any) -> dict[str, Any]:
        """
        :return: :attr:`text` as the one choice of a completion, in the shape llama.cpp
            returns it.
        """
        self.completion_settings.append(settings)
        return {CompletionKey.CHOICES: [{CompletionKey.TEXT: self.text}]}


@dataclass(kw_only=True)
class LanguageModelWritingTextsInTurn:
    """
    Takes the place of :class:`llama_cpp.Llama`: writes the next of a list of texts for
    each prompt, and keeps every prompt.
    """

    texts: list[str]
    """
    What the model writes, one text per prompt, in prompt order.
    """

    prompts: list[str] = field(default_factory=list)
    """
    The prompt of each :meth:`create_completion` call, in call order.
    """

    @called_positionally
    def create_completion(self, prompt: str, **settings: Any) -> dict[str, Any]:
        """
        :return: The next of :attr:`texts` as the one choice of a completion, in the
            shape llama.cpp returns it.
        """
        text = self.texts[len(self.prompts)]
        self.prompts.append(prompt)
        return {CompletionKey.CHOICES: [{CompletionKey.TEXT: text}]}
