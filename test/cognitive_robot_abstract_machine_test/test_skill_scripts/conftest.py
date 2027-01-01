"""
Loading the scripts of a skill, which import each other from their own folder.
"""

from __future__ import annotations

import importlib
import sys
from collections.abc import Iterator
from contextlib import contextmanager
from enum import StrEnum
from pathlib import Path
from types import ModuleType

import pytest

from cognitive_robot_abstract_machine.orm_interfaces import REPOSITORY_ROOT

# %% skills


class SkillFolder(StrEnum):
    """
    The folders of the skills whose scripts are tested.
    """

    HSR_MONITORING = "hsr-monitoring"
    """
    Watching a running robot.
    """

    REAL_VS_SIM = "real-vs-sim"
    """
    Comparing a recorded run with its simulation.
    """

    RUN_TESTS = "run-tests"
    """
    Running tests with a memory cap.
    """

    SIMULATION_TESTS = "simulation-tests"
    """
    Checking simulated runs.
    """

    SPLIT_INTO_FEATURE_BRANCHES = "split-into-feature-branches"
    """
    Splitting recent work into branches.
    """

    @property
    def scripts(self) -> Path:
        """
        The folder with the scripts of the skill.
        """
        return REPOSITORY_ROOT / ".claude" / "skills" / self / "scripts"


# %% loading


@contextmanager
def import_script(*, skill: SkillFolder, module_name: str) -> Iterator[ModuleType]:
    """
    Import a script as if it was run from its folder.

    Afterwards the modules of the folder are forgotten, since those of other skills have
    the same names.
    """
    folder_modules = {file.stem for file in skill.scripts.glob("*.py")}
    with pytest.MonkeyPatch.context() as patch:
        patch.syspath_prepend(str(skill.scripts))
        for name in folder_modules:
            patch.delitem(sys.modules, name, raising=False)
        yield importlib.import_module(module_name)
        for name in folder_modules:
            sys.modules.pop(name, None)
