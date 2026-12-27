"""
The files the inference package ships and reads.
"""

from __future__ import annotations

from pathlib import Path

from krrood.patterns.path_enumeration import PathEnumeration


# %% Resource files
class InferenceResourcePath(PathEnumeration):
    """
    The files the inference package ships and reads.
    """

    PLAN_GRAMMAR = Path(__file__).parent / "resources" / "plan_grammar.gbnf"
    """
    The llama.cpp grammar that holds the model to the plan format.
    """

    INTRODUCTION_GRAMMAR = (
        Path(__file__).parent / "resources" / "introduction_grammar.gbnf"
    )
    """
    The llama.cpp grammar that holds the model to a guest's name and favourite drink.
    """

    INTRODUCTION_PROMPT = (
        Path(__file__).parent / "resources" / "introduction_prompt.chatml"
    )
    """
    The prompt template that asks the model for a guest's name and favourite drink.
    """

    KNOWN_DRINKS = Path(__file__).parent / "resources" / "known_drinks.csv"
    """
    The drinks the robot knows, one per line, spelled as it should say them.
    """
