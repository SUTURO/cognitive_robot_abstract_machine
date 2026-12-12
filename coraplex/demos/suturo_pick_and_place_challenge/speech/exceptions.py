"""
The errors of the speech of the pick-and-place demos.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException

# %% saying sentences on this computer


@dataclass(kw_only=True)
class SpeechSynthesizerMissing(DataclassException):
    """
    Raised when the program that would say sentences out loud is not installed.
    """

    program: str
    """
    The command line program that was looked for.
    """

    def error_message(self) -> str:
        return f"The speech synthesizer {self.program!r} is not installed."

    def suggest_correction(self) -> str:
        return "Install speech-dispatcher, which provides it: sudo apt install speech-dispatcher"
