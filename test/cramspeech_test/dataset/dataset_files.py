"""
The data files of the cramspeech tests.
"""

from __future__ import annotations

# %% Imports
from pathlib import Path

from krrood.patterns.path_enumeration import PathEnumeration


# %% Language model texts
class ModelPromptFile(PathEnumeration):
    """
    Text a language model reads, kept next to the tests that compare a prompt with it.
    """

    PLANNING_CONVERSATION = Path(__file__).parent / "planning_conversation.chatml"
    """
    A conversation of a plan model after one turn of two queries, with the field
    ``planning_prompt``.
    """


# %% Language models
class LanguageModelFile(PathEnumeration):
    """
    Models in GGUF format that are small enough to be kept next to the tests.
    """

    BYTE_VOCABULARY = Path(__file__).parent / "byte_vocabulary.gguf"
    """
    A vocabulary without weights: token 0 to 255 write the byte of that number, and three
    more tokens stand for an unknown text and for the start and the end of a text.
    """


# %% Piper voices
class DownloadedVoiceFile(PathEnumeration):
    """
    The files of a Piper voice as the voice repository serves them, its model left out
    since tests never run it.
    """

    MODEL = Path(__file__).parent / "voice.onnx"
    """
    The model of a voice that speaks at 22050 Hz, like the HSR's voice.
    """

    CONFIGURATION = Path(__file__).parent / "voice.onnx.json"
    """
    The configuration of :attr:`MODEL`.
    """
