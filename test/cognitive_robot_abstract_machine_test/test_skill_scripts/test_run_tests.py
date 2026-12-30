"""
Tests that a test run which could harm the machine is refused.
"""

from __future__ import annotations

import subprocess

import pytest

from cognitive_robot_abstract_machine.orm_interfaces import REPOSITORY_ROOT

from .conftest import SkillFolder


@pytest.mark.parametrize(
    ("arguments", "exit_status"),
    [
        ([], 2),
        (["test"], 2),
        (["."], 2),
        (["test/no_such_test"], 2),
        (["--memory", "1000000G", "test/version_test"], 3),
    ],
)
def test_a_dangerous_or_unclear_run_is_refused(arguments: list[str], exit_status: int):
    script = SkillFolder.RUN_TESTS.scripts / "run_tests.sh"

    run = subprocess.run([script, "--checkout", REPOSITORY_ROOT, *arguments])

    assert run.returncode == exit_status
