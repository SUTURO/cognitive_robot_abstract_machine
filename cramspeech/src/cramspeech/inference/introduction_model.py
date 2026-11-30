"""
Reading a guest's name and favourite drink from what the guest answered, with a general
instruct language model held to the answer format by a grammar.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from enum import StrEnum
from functools import cached_property
from pathlib import Path

import huggingface_hub

from llama_cpp import LlamaGrammar
from typing_extensions import Any

from cramspeech.inference.language_model import GrammarConstrainedModel
from cramspeech.inference.resource_files import InferenceResourcePath


# %% Guest introduction
class GuestDetail(StrEnum):
    """
    What a guest tells the robot about themselves, as the model's answer keys it.
    """

    NAME = "name"
    """
    The guest's name.
    """

    FAVOURITE_DRINK = "drink"
    """
    The drink the guest likes most.
    """


@dataclass(kw_only=True)
class GuestIntroduction:
    """
    What a guest said about themselves so far; a detail the guest did not say is
    ``None``.
    """

    name: str | None
    """
    The guest's name.
    """

    favourite_drink: str | None
    """
    The drink the guest likes most, spelled as the robot knows it where it does.
    """

    @classmethod
    def from_json(cls, *, payload: dict[str, Any]) -> GuestIntroduction:
        """
        :param payload: The model's answer in the format of the introduction grammar.
        :return: The details the answer holds.
        """
        return cls(
            name=payload[GuestDetail.NAME],
            favourite_drink=payload[GuestDetail.FAVOURITE_DRINK],
        )

    @property
    def missing_details(self) -> list[GuestDetail]:
        """
        :return: The details the guest has not said yet, the name first.
        """
        values = {
            GuestDetail.NAME: self.name,
            GuestDetail.FAVOURITE_DRINK: self.favourite_drink,
        }
        return [detail for detail, value in values.items() if value is None]

    def merge(self, *, later_introduction: GuestIntroduction) -> GuestIntroduction:
        """
        :param later_introduction: What the guest said when asked again.
        :return: Every detail of this introduction, and the details only the later one
            holds.
        """
        return GuestIntroduction(
            name=self.name or later_introduction.name,
            favourite_drink=self.favourite_drink or later_introduction.favourite_drink,
        )


# %% Introduction model
class DefaultIntroductionModel(StrEnum):
    """
    Where the instruct model the robot reads introductions with is downloaded
    from, on Hugging Face.
    """

    REPOSITORY = "Qwen/Qwen2.5-1.5B-Instruct-GGUF"
    """
    The repository of Qwen 2.5 with 1.5 billion parameters in GGUF format.
    """

    FILE = "qwen2.5-1.5b-instruct-q4_k_m.gguf"
    """
    The model with 4-bit weights, about 1 GB.
    """


@dataclass(kw_only=True)
class IntroductionModel(GrammarConstrainedModel):
    """
    Reads a guest's name and favourite drink from the guest's answer to a question, with
    a general instruct model in the chat format of Qwen.
    """

    maximum_output_token_count: int = 64
    """
    The most tokens the model writes for one answer, far more than a name and a drink
    take.
    """

    @classmethod
    def from_hugging_face(cls) -> IntroductionModel:
        """
        :return: A model of :class:`DefaultIntroductionModel`, downloaded into the
            Hugging Face cache on the first call and taken from there afterwards.
        """
        model_file = huggingface_hub.hf_hub_download(
            repo_id=DefaultIntroductionModel.REPOSITORY,
            filename=DefaultIntroductionModel.FILE,
        )
        return cls(model_path=Path(model_file))

    @cached_property
    def known_drinks(self) -> list[str]:
        """
        :return: The drinks the robot knows, spelled as it says them.
        """
        lines = InferenceResourcePath.KNOWN_DRINKS.read_text().splitlines()
        return [line.strip() for line in lines if line.strip()]

    @cached_property
    def prompt_template(self) -> str:
        """
        :return: The text the model continues, with the fields ``known_drinks``,
            ``question``, ``answer`` and ``robot_name``.
        """
        return InferenceResourcePath.INTRODUCTION_PROMPT.read_text()

    @cached_property
    def grammar(self) -> LlamaGrammar:
        """
        :return: The grammar that holds the model to a name and a drink, each possibly
            ``null``.
        """
        return LlamaGrammar.from_file(
            InferenceResourcePath.INTRODUCTION_GRAMMAR, verbose=False
        )

    def read_introduction(
        self, *, question: str, answer: str, robot_name: str
    ) -> GuestIntroduction:
        """
        :param question: What the robot asked the guest.
        :param answer: The transcript of the guest's answer.
        :param robot_name: The robot's own name, which is never the guest's.
        :return: The name and favourite drink the guest said in the answer; a name the
            model took from the robot's own name is dropped.
        """
        prompt = self.prompt_template.format(
            known_drinks=", ".join(self.known_drinks),
            question=question,
            answer=answer,
            robot_name=robot_name,
        )
        model_answer = self.complete(prompt=prompt, grammar=self.grammar)
        introduction = GuestIntroduction.from_json(
            payload=json.loads(model_answer.text)
        )
        if introduction.name is None or introduction.name.casefold() != (
            robot_name.casefold()
        ):
            return introduction
        return GuestIntroduction(
            name=None, favourite_drink=introduction.favourite_drink
        )
