#!/usr/bin/env python3
"""
Check finished simulation runs against expectations::

    check_runs.py EXPECTATIONS.json RUN...

A run is a folder with a ``log.json``, and what it printed beside it in ``RUN.log``. The
expectations are a list of objects::

    name        what is expected, in plain words
    value       where the number is in log.json: keys and list positions joined by dots.
                "*" takes every entry of a list, of which the worst counts;
                "name=lift" takes the first entry whose "name" starts with "lift"
    magnitude   true to ignore the sign
    at_most     the upper limit
    at_least    the lower limit
    log_lacks   instead of value: a pattern that must not be in the printed output
    needed      the share of runs that have to meet it, 1 if left out

A missing value is not met. The exit status is 0 only if every expectation is met.
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import re
import sys
from abc import ABC, abstractmethod
from dataclasses import dataclass
from enum import StrEnum
from pathlib import Path

from scipy.stats import binomtest
from typing_extensions import Any

from exceptions import InvalidExpectationKeys, MissingRun

logger = logging.getLogger(__name__)

# %% runs


@dataclass(kw_only=True)
class SimulationRun:
    """
    What one finished run of a demo left behind.
    """

    folder: Path
    """
    The folder the demo wrote to.
    """

    def __post_init__(self) -> None:
        """
        Refuse a run that left nothing behind.
        """
        if not self.folder.is_dir() and not self.printed_output_file.is_file():
            raise MissingRun(folder=self.folder)

    @property
    def printed_output_file(self) -> Path:
        """
        The file with what the run printed.
        """
        return self.folder.with_name(f"{self.folder.name}.log")

    def read_measurements(self) -> Any:
        """
        :return: The numbers the demo wrote down; none if it stopped before that.
        """
        file = self.folder / "log.json"
        return json.loads(file.read_text()) if file.is_file() else None


# %% finding a value


@dataclass(kw_only=True)
class ValuePath:
    """
    The way to one or several numbers in nested lists and dictionaries.
    """

    steps: list[str]
    """
    The key, list position, ``*`` or ``key=beginning`` of each level.
    """

    def find_numbers(self, *, data: Any) -> list[float]:
        """
        :param data: The data to search.
        :return: The finite numbers the path leads to, none if it leads nowhere.
        """
        if not self.steps:
            is_number = isinstance(data, (int, float)) and math.isfinite(data)
            return [data] if is_number else []
        rest = ValuePath(steps=self.steps[1:])
        return [
            number
            for entry in self.select_entries(data=data)
            for number in rest.find_numbers(data=entry)
        ]

    def select_entries(self, *, data: Any) -> list[Any]:
        """
        :param data: The data of the current level.
        :return: The entries the first step leads to.
        """
        step = self.steps[0]
        if isinstance(data, dict):
            return [data[step]] if step in data else []
        if not isinstance(data, list):
            return []
        if step == "*":
            return data
        key, equals_sign, beginning = step.partition("=")
        if equals_sign:
            matching = [e for e in data if str(e.get(key, "")).startswith(beginning)]
            return matching[:1]
        position = int(step)
        return [data[position]] if -len(data) <= position < len(data) else []


# %% expectations


class ExpectationKey(StrEnum):
    """
    The keys of an expectation in the expectations file.
    """

    NAME = "name"
    """
    What is expected.
    """

    VALUE = "value"
    """
    The path to the number.
    """

    MAGNITUDE = "magnitude"
    """
    Whether the sign is ignored.
    """

    AT_MOST = "at_most"
    """
    The upper limit.
    """

    AT_LEAST = "at_least"
    """
    The lower limit.
    """

    LOG_LACKS = "log_lacks"
    """
    The pattern that must not be in the printed output.
    """

    NEEDED = "needed"
    """
    The share of runs that have to meet it.
    """


@dataclass(kw_only=True)
class Finding:
    """
    What one run shows about an expectation.
    """

    shown_value: str
    """
    The measured value, as text for the table.
    """

    is_met: bool
    """
    Whether the run meets the expectation.
    """


@dataclass(kw_only=True)
class Expectation(ABC):
    """
    Something a share of the runs has to meet.
    """

    name: str
    """
    What is expected, in plain words.
    """

    needed_share: float = 1.0
    """
    The share of runs that have to meet it.
    """

    @abstractmethod
    def judge_run(self, *, run: SimulationRun) -> Finding:
        """
        :param run: The run to look at.
        :return: What it shows, and whether that is enough.
        """

    def count_needed_runs(self, *, run_count: int) -> int:
        """
        :param run_count: How many runs there are.
        :return: How many of them have to meet the expectation.
        """
        # rounded first, since 0.8 * 10 may lie just above 8
        return math.ceil(round(self.needed_share * run_count, 9))

    @classmethod
    def from_json(cls, *, data: dict[str, Any]) -> Expectation:
        """
        :param data: An entry of the expectations file.
        :return: The expectation it describes.
        """
        keys = set(data)
        common = {ExpectationKey.NAME, ExpectationKey.NEEDED}
        limits = {ExpectationKey.AT_MOST, ExpectationKey.AT_LEAST}
        needed_share = data.get(ExpectationKey.NEEDED, 1.0)
        if keys - common == {ExpectationKey.LOG_LACKS} and ExpectationKey.NAME in keys:
            return AbsentText(
                name=data[ExpectationKey.NAME],
                needed_share=needed_share,
                pattern=data[ExpectationKey.LOG_LACKS],
            )
        value_keys = common | limits | {ExpectationKey.VALUE, ExpectationKey.MAGNITUDE}
        is_complete = {ExpectationKey.NAME, ExpectationKey.VALUE} <= keys
        if not is_complete or not limits & keys or keys - value_keys:
            raise InvalidExpectationKeys(keys=sorted(keys))
        return NumberWithinLimits(
            name=data[ExpectationKey.NAME],
            needed_share=needed_share,
            path=ValuePath(steps=data[ExpectationKey.VALUE].split(".")),
            ignores_sign=data.get(ExpectationKey.MAGNITUDE, False),
            lower_limit=data.get(ExpectationKey.AT_LEAST, -math.inf),
            upper_limit=data.get(ExpectationKey.AT_MOST, math.inf),
        )


@dataclass(kw_only=True)
class AbsentText(Expectation):
    """
    A text that the run must not have printed.
    """

    pattern: str
    """
    The regular expression of the text.
    """

    def judge_run(self, *, run: SimulationRun) -> Finding:
        if not run.printed_output_file.is_file():
            return Finding(shown_value="missing", is_met=False)
        output = run.printed_output_file.read_text(errors="replace")
        count = len(re.findall(self.pattern, output))
        return Finding(shown_value=f"{count}x", is_met=count == 0)


@dataclass(kw_only=True)
class NumberWithinLimits(Expectation):
    """
    Measured numbers that all have to lie within limits.
    """

    path: ValuePath
    """
    Where the numbers are in the measurements.
    """

    ignores_sign: bool = False
    """
    Whether only the magnitude of the numbers counts.
    """

    lower_limit: float = -math.inf
    """
    The smallest number that is good enough.
    """

    upper_limit: float = math.inf
    """
    The largest number that is good enough.
    """

    def judge_run(self, *, run: SimulationRun) -> Finding:
        numbers = self.path.find_numbers(data=run.read_measurements())
        if not numbers:
            return Finding(shown_value="missing", is_met=False)
        if self.ignores_sign:
            numbers = [abs(number) for number in numbers]
        worst = min(
            numbers,
            key=lambda number: min(
                number - self.lower_limit, self.upper_limit - number
            ),
        )
        return Finding(
            shown_value=f"{worst:g}",
            is_met=self.lower_limit <= worst <= self.upper_limit,
        )


# %% the table


@dataclass(kw_only=True)
class ExpectationResult:
    """
    How all runs did on one expectation.
    """

    expectation: Expectation
    """
    What was expected.
    """

    findings: list[Finding]
    """
    What each run shows.
    """

    @property
    def met_count(self) -> int:
        """
        How many runs meet the expectation.
        """
        return sum(finding.is_met for finding in self.findings)

    @property
    def needed_count(self) -> int:
        """
        How many runs have to.
        """
        return self.expectation.count_needed_runs(run_count=len(self.findings))

    @property
    def is_passed(self) -> bool:
        """
        Whether enough runs meet the expectation.
        """
        return self.met_count >= self.needed_count

    def to_table_row(self) -> str:
        """
        :return: The Markdown table row, in which values that are not good enough are
            bold.
        """
        interval = binomtest(self.met_count, len(self.findings)).proportion_ci(
            method="wilson"
        )
        cells = [
            self.expectation.name,
            *(
                finding.shown_value if finding.is_met else f"**{finding.shown_value}**"
                for finding in self.findings
            ),
            f"{self.met_count} of {len(self.findings)}",
            str(self.needed_count),
            f"{100 * interval.low:.0f}-{100 * interval.high:.0f} %",
            "pass" if self.is_passed else "FAIL",
        ]
        return f"| {' | '.join(cells)} |"


def main() -> None:
    """
    Print the table of all expectations and runs.
    """
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("expectations", type=Path)
    parser.add_argument("runs", type=Path, nargs="+")
    arguments = parser.parse_args()
    runs = [SimulationRun(folder=folder) for folder in arguments.runs]
    expectations = [
        Expectation.from_json(data=entry)
        for entry in json.loads(arguments.expectations.read_text())
    ]
    results = [
        ExpectationResult(
            expectation=expectation,
            findings=[expectation.judge_run(run=run) for run in runs],
        )
        for expectation in expectations
    ]
    run_names = " | ".join(run.folder.name for run in runs)
    logger.info(
        "| Expectation | %s | Met | Needed | Likely share | Result |", run_names
    )
    logger.info("%s|", "|---" * (len(runs) + 5))
    for result in results:
        logger.info(result.to_table_row())
    logger.info(
        "\nBold: not met. Likely share: 95 % interval of the share of good runs."
    )
    sys.exit(not all(result.is_passed for result in results))


if __name__ == "__main__":
    main()
