"""
A language model without weights that writes byte by byte, to try out what a grammar
lets a model write.
"""

from __future__ import annotations

# %% Imports
import ctypes
from contextlib import contextmanager
from dataclasses import dataclass
from functools import cached_property

from cramspeech.inference.turn_grammar import GrammarRule
from llama_cpp import (
    Llama,
    llama_model_get_vocab,
    llama_sampler_accept,
    llama_sampler_apply,
    llama_sampler_free,
    llama_sampler_init_grammar,
    llama_sampler_p_ctypes,
    llama_token_data,
    llama_token_data_array,
)
from typing_extensions import TYPE_CHECKING, Iterator, Sequence

from .dataset_files import LanguageModelFile

if TYPE_CHECKING:
    from random import Random


# %% Language model
@dataclass(kw_only=True)
class ByteLanguageModel:
    """
    Asks llama.cpp itself what a grammar allows, with one token per byte so that the
    vocabulary of no real model limits the answer.
    """

    @cached_property
    def vocabulary(self) -> Llama:
        """
        The loaded vocabulary.
        """
        return Llama(
            model_path=str(LanguageModelFile.BYTE_VOCABULARY),
            vocab_only=True,
            verbose=False,
        )

    @contextmanager
    def start_text(self, *, grammar_text: str) -> Iterator[llama_sampler_p_ctypes]:
        """
        :param grammar_text: A grammar in the GBNF format of llama.cpp.
        :return: What keeps track of how far a new text has come in the grammar.
        """
        sampler = llama_sampler_init_grammar(
            llama_model_get_vocab(self.vocabulary.model),
            grammar_text.encode(),
            GrammarRule.ROOT.encode(),
        )
        assert sampler, "llama.cpp cannot read the grammar."
        yield sampler
        llama_sampler_free(sampler)

    @staticmethod
    def find_allowed_tokens(
        *, sampler: llama_sampler_p_ctypes, tokens: Sequence[int]
    ) -> list[int]:
        """
        :param sampler: How far the text has come in its grammar.
        :param tokens: The tokens to choose from.
        :return: Those that may come next.
        """
        candidates = (llama_token_data * len(tokens))(
            *(llama_token_data(token, 0.0, 0.0) for token in tokens)
        )
        llama_sampler_apply(
            sampler,
            ctypes.byref(llama_token_data_array(candidates, len(tokens), -1, False)),
        )
        return [candidate.id for candidate in candidates if candidate.logit == 0.0]

    def may_write(self, *, grammar_text: str, text: str) -> bool:
        """
        :param grammar_text: A grammar in the GBNF format of llama.cpp.
        :param text: A complete text.
        :return: Whether a model held to the grammar can write exactly the text.
        """
        with self.start_text(grammar_text=grammar_text) as sampler:
            for token in (*text.encode(), self.vocabulary.token_eos()):
                if not self.find_allowed_tokens(sampler=sampler, tokens=[token]):
                    return False
                llama_sampler_accept(sampler, token)
        return True

    def write_random_text(
        self, *, grammar_text: str, beginning: str, random: Random
    ) -> str:
        """
        :param grammar_text: A grammar in the GBNF format of llama.cpp.
        :param beginning: How the text starts.
        :param random: Chooses among the ASCII characters that may come next, a quote
            more often than others so that quoted texts stay short.
        :return: A complete text of the grammar.
        """
        end = self.vocabulary.token_eos()
        with self.start_text(grammar_text=grammar_text) as sampler:
            written = [*beginning.encode()]
            for token in written:
                llama_sampler_accept(sampler, token)
            while True:
                allowed = self.find_allowed_tokens(
                    sampler=sampler, tokens=[*range(128), end]
                )
                weights = [20 if chr(token) in "'\"" else 1 for token in allowed]
                [token] = random.choices(allowed, weights=weights)
                llama_sampler_accept(sampler, token)
                if token == end:
                    return bytes(written).decode()
                written.append(token)
