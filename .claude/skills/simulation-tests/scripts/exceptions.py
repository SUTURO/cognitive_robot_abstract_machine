"""
The errors in what the runs are checked against.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from krrood.exceptions import DataclassException


@dataclass(kw_only=True)
class InvalidExpectationKeys(DataclassException):
    """
    An expectation has keys it must not have, or lacks some it needs.
    """

    keys: list[str]
    """
    The keys it has.
    """

    def error_message(self) -> str:
        return f"An expectation cannot be made of the keys {self.keys}."

    def suggest_correction(self) -> str:
        return (
            "Give it a name, and either log_lacks, or value with at_most, at_least or "
            "both."
        )


@dataclass(kw_only=True)
class MissingRun(DataclassException):
    """
    A run that should be checked left nothing behind.
    """

    folder: Path
    """
    Where the run was expected.
    """

    def error_message(self) -> str:
        return f"There is neither a folder {self.folder} nor a log beside it."

    def suggest_correction(self) -> str:
        return "Name the folder the demo wrote the run to."
