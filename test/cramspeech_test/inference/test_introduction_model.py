"""
What the introduction model makes of the text its language model writes for a guest's
answer.
"""

from __future__ import annotations

from pathlib import Path

import pytest
import huggingface_hub
from cramspeech.inference.introduction_model import (
    DefaultIntroductionModel,
    GuestDetail,
    GuestIntroduction,
    IntroductionModel,
)
from cramspeech.inference.resource_files import InferenceResourcePath
from llama_cpp import LlamaGrammar

from ..dataset.language_model_stand_ins import LanguageModelWritingTextsInTurn


# %% Fixtures
def introduction_model_writing(texts: list[str]) -> IntroductionModel:
    """
    :param texts: What the language model writes, one text per answer read.
    :return: An introduction model whose language model writes *texts*.
    """
    model = IntroductionModel(model_path=Path("instruct_model.gguf"))
    model.language_model = LanguageModelWritingTextsInTurn(texts=texts)
    return model


# %% Reading introductions
def test_name_and_drink_become_the_introduction() -> None:
    """
    The model's JSON is read into the guest's name and favourite drink.
    """
    model = introduction_model_writing(['{"name":"Anna","drink":"iced tea"}'])

    introduction = model.read_introduction(
        question="What's your name?",
        answer="I'm Anna and I like ice tea.",
        robot_name="Toya",
    )

    assert introduction == GuestIntroduction(name="Anna", favourite_drink="iced tea")


def test_unsaid_details_are_none() -> None:
    """
    A detail the model writes as null is missing from the introduction.
    """
    model = introduction_model_writing(['{"name":"Ben","drink":null}'])

    introduction = model.read_introduction(
        question="Your name?", answer="It's Ben.", robot_name="Toya"
    )

    assert introduction.missing_details == [GuestDetail.FAVOURITE_DRINK]


def test_prompt_holds_the_known_drinks_the_dialogue_and_the_robots_name() -> None:
    """
    The model is told every known drink, what the robot asked, what it heard and the
    robot's own name.
    """
    model = introduction_model_writing(['{"name":null,"drink":null}'])
    question = "What is your favourite drink?"
    answer = "Orange juice."

    robot_name = "Toya"

    model.read_introduction(question=question, answer=answer, robot_name=robot_name)

    [prompt] = model.language_model.prompts
    known_drinks = InferenceResourcePath.KNOWN_DRINKS.read_text().split()
    assert all(drink in prompt for drink in known_drinks)
    assert question in prompt
    assert answer in prompt
    assert robot_name in prompt


def test_robots_own_name_is_never_the_guests() -> None:
    """
    A name the model copied from the robot's greeting is dropped; the drink is kept.
    """
    robot_name = "Toya"
    model = introduction_model_writing([f'{{"name":"{robot_name}","drink":"cola"}}'])

    introduction = model.read_introduction(
        question=f"Hi, I'm {robot_name}.", answer="Cola.", robot_name=robot_name
    )

    assert introduction == GuestIntroduction(name=None, favourite_drink="cola")


def test_introduction_grammar_loads() -> None:
    """
    llama.cpp accepts the grammar the model is held to.
    """
    model = IntroductionModel(model_path=Path("instruct_model.gguf"))

    assert isinstance(model.grammar, LlamaGrammar)


# %% Downloading the model
def test_default_model_is_downloaded_from_hugging_face(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """
    Without a model file, the default model is fetched into the Hugging Face cache,
    outside the repository.
    """
    requests: list[tuple[str, str]] = []
    downloaded_file = tmp_path / DefaultIntroductionModel.FILE

    def download(*, repo_id: str, filename: str) -> str:
        """
        Takes the place of :func:`huggingface_hub.hf_hub_download`.

        :return: Where the file would be cached.
        """
        requests.append((repo_id, filename))
        return str(downloaded_file)

    monkeypatch.setattr(huggingface_hub, "hf_hub_download", download)

    model = IntroductionModel.from_hugging_face()

    assert requests == [
        (DefaultIntroductionModel.REPOSITORY, DefaultIntroductionModel.FILE)
    ]
    assert model.model_path == downloaded_file


# %% Merging introductions
@pytest.mark.parametrize(
    "earlier, later, merged",
    [
        (
            GuestIntroduction(name="Anna", favourite_drink=None),
            GuestIntroduction(name=None, favourite_drink="cola"),
            GuestIntroduction(name="Anna", favourite_drink="cola"),
        ),
        (
            GuestIntroduction(name="Anna", favourite_drink=None),
            GuestIntroduction(name="Hannah", favourite_drink="milk"),
            GuestIntroduction(name="Anna", favourite_drink="milk"),
        ),
    ],
)
def test_merging_keeps_earlier_details_and_adds_missing_ones(
    earlier: GuestIntroduction, later: GuestIntroduction, merged: GuestIntroduction
) -> None:
    """
    A detail the guest already told is not overwritten by a later answer.
    """
    assert earlier.merge(later_introduction=later) == merged
