"""
What a robot's data looks like while everything works.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

from krrood.adapters.json_serializer import from_json, to_json


@dataclass(kw_only=True)
class JointRange:
    """
    The positions a joint may take, in radians or metres.
    """

    lower: float
    """
    The smallest position.
    """

    upper: float
    """
    The largest position.
    """

    def distance_outside(self, *, position: float) -> float:
        """
        :return: How far the position lies outside; not positive if it lies inside.
        """
        return max(self.lower - position, position - self.upper)

    def extend(self, *, other: JointRange) -> JointRange:
        """
        :return: The smallest range that contains both.
        """
        return JointRange(
            lower=min(self.lower, other.lower), upper=max(self.upper, other.upper)
        )


@dataclass(kw_only=True)
class NormalState:
    """
    What was usual while the robot worked properly.
    """

    learned_at: str = ""
    """
    When it was learned; empty if nothing is known.
    """

    rates: dict[str, float] = field(default_factory=dict)
    """
    The messages per second of each topic.
    """

    ages: dict[str, float] = field(default_factory=dict)
    """
    How old the messages of each topic were when they arrived, in seconds.
    """

    joint_ranges: dict[str, JointRange] = field(default_factory=dict)
    """
    The positions each joint took.

    Some real joints leave the limits of the robot's description even when all is well.
    """

    @property
    def is_known(self) -> bool:
        """
        Whether anything has been learned.
        """
        return bool(self.learned_at)

    def save(self, *, file: Path) -> None:
        """
        :param file: The file to write; its folder is created.
        """
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(json.dumps(to_json(self), indent=1))

    @classmethod
    def from_file(cls, *, file: Path) -> NormalState:
        """
        :param file: A file :meth:`save` wrote; if there is none, nothing is known.
        """
        return from_json(json.loads(file.read_text())) if file.is_file() else cls()
