"""
The errors of the pick-and-place demonstrations of this folder.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException

# %% what a demonstration supports


@dataclass(kw_only=True)
class PerceptionNotSupported(DataclassException):
    """
    A demonstration that cannot perceive was asked to.
    """

    demonstration_type: type
    """
    The class of the demonstration.
    """

    def error_message(self) -> str:
        return f"{self.demonstration_type.__name__} cannot perceive what it takes."

    def suggest_correction(self) -> str:
        return "Run it without perception."
