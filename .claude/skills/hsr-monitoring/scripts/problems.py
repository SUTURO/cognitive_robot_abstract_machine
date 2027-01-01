"""
The beginnings and ends of the problems of a watched robot.
"""

from __future__ import annotations

import json
import logging
import math
import time
from dataclasses import dataclass, field
from datetime import datetime
from enum import IntEnum, StrEnum
from pathlib import Path

logger = logging.getLogger(__name__)

# %% names


class Severity(IntEnum):
    """
    How much a problem matters, as a level of :mod:`logging`.
    """

    INFO = logging.INFO
    """
    Worth keeping, but no reason to act.
    """

    WARNING = logging.WARNING
    """
    Out of the ordinary.
    """

    ERROR = logging.ERROR
    """
    Something does not work.
    """


class ProblemState(StrEnum):
    """
    Why something is said about a problem.
    """

    SEEN = "seen"
    """
    It was a single moment.
    """

    BEGINS = "begins"
    """
    It has begun and goes on.
    """

    STILL_THERE = "still there"
    """
    It has come back and stays longer this time.
    """

    OVER = "over"
    """
    It was no longer reported.
    """


# %% problems


@dataclass(kw_only=True)
class Problem:
    """
    Something out of the ordinary, however often it comes back.
    """

    key: str
    """
    What tells it from other problems.
    """

    severity: Severity
    """
    How much it matters.
    """

    text: str = ""
    """
    What was said about it last.
    """

    count: int = 0
    """
    How often it has begun or was seen.
    """

    last_seen: float = -math.inf
    """
    When it was last reported, on the monotonic clock.
    """

    began: float | None = None
    """
    When it began, on the monotonic clock; none while it is over.
    """

    total_duration: float = 0.0
    """
    How long it has lasted altogether, in seconds.
    """

    is_long: bool = False
    """
    Whether its current or last occurrence went on for long.
    """


@dataclass(kw_only=True)
class ProblemLog:
    """
    Keeps every problem, and prints only what is worth reading: the first time and its
    end, later only every round number of times and the occurrences that last long.
    """

    file: Path
    """
    The file every beginning and end is appended to, as one JSON object per line.
    """

    printed_severity: Severity = Severity.WARNING
    """
    The severity from which problems are printed.
    """

    printed_counts: tuple[int, ...] = (1, 5, 20, 100, 500)
    """
    The number of times a problem is printed at.
    """

    closing_time: float = 2.0
    """
    How long, in seconds, a problem may go unreported before it is over.
    """

    long_duration: float = 10.0
    """
    How long, in seconds, a problem has to last to be printed whatever its count.
    """

    problems: dict[str, Problem] = field(default_factory=dict)
    """
    Every problem so far by its key.
    """

    @property
    def open_problems(self) -> list[Problem]:
        """
        The problems that go on.
        """
        return [p for p in self.problems.values() if p.began is not None]

    def report_moment(self, *, key: str, severity: Severity, text: str) -> None:
        """
        Report something that happened at one moment; moments less than a second apart
        count once.
        """
        problem = self.update_problem(key=key, severity=severity, text=text)
        is_repeated = time.monotonic() - problem.last_seen < 1
        problem.last_seen = time.monotonic()
        if is_repeated:
            return
        problem.count += 1
        self.write(problem=problem, state=ProblemState.SEEN)

    def report_ongoing(self, *, key: str, severity: Severity, text: str) -> None:
        """
        Report something that is out of the ordinary now; to be repeated for as long as it
        is.
        """
        problem = self.update_problem(key=key, severity=severity, text=text)
        problem.last_seen = time.monotonic()
        if problem.began is not None:
            return
        problem.began = problem.last_seen
        problem.count += 1
        problem.is_long = False
        self.write(problem=problem, state=ProblemState.BEGINS)

    def update_problem(self, *, key: str, severity: Severity, text: str) -> Problem:
        """
        :return: The problem with the key, which now says the text.
        """
        problem = self.problems.setdefault(key, Problem(key=key, severity=severity))
        problem.text = text
        return problem

    def keep_open(self) -> None:
        """
        Let no problem end for now, because nothing is known about any of them.
        """
        for problem in self.open_problems:
            problem.last_seen = time.monotonic()

    def close_unreported(self) -> None:
        """
        End the problems that are no longer reported, and tell of those that stay.
        """
        now = time.monotonic()
        for problem in self.open_problems:
            if now - problem.last_seen > self.closing_time:
                problem.total_duration += problem.last_seen - problem.began
                self.write(problem=problem, state=ProblemState.OVER)
                problem.began = None
            elif now - problem.began > self.long_duration and not problem.is_long:
                problem.is_long = True
                if problem.count not in self.printed_counts:
                    self.write(problem=problem, state=ProblemState.STILL_THERE)

    def write(self, *, problem: Problem, state: ProblemState) -> None:
        """
        Append a line to the file, and print it if it is worth reading.
        """
        line = {
            "time": datetime.now().isoformat(timespec="seconds"),
            "state": state,
            "key": problem.key,
            "severity": problem.severity.name,
            "text": problem.text,
            "count": problem.count,
        }
        with self.file.open("a") as file:
            file.write(json.dumps(line) + "\n")
        is_count_printed = problem.count in self.printed_counts
        if state == ProblemState.OVER:
            is_count_printed = problem.count == 1
        is_severe = problem.severity >= self.printed_severity
        if not is_severe or not (is_count_printed or problem.is_long):
            return
        details = f" (now {problem.count} times)" if problem.count > 1 else ""
        if state == ProblemState.OVER:
            details += f" (lasted {problem.last_seen - problem.began:.0f} s)"
        logger.log(problem.severity, "%s: %s%s", state, problem.text, details)
