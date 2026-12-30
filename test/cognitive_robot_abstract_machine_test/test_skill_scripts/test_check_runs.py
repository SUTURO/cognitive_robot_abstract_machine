"""
Tests for checking simulated runs against expectations.
"""

from __future__ import annotations

import json
from collections.abc import Iterator
from pathlib import Path
from types import ModuleType

import pytest

from .conftest import SkillFolder, import_script

# %% runs


@pytest.fixture
def check_runs() -> Iterator[ModuleType]:
    """
    The script.
    """
    skill = SkillFolder.SIMULATION_TESTS
    with import_script(skill=skill, module_name="check_runs") as module:
        yield module


@pytest.fixture
def run(check_runs: ModuleType, tmp_path: Path):
    """
    A run with two grasps and a named step, that dropped nothing.
    """
    folder = tmp_path / "run"
    folder.mkdir()
    measurements = {
        "grasps": [{"offset": 4.0}, {"offset": -12.0}],
        "steps": [{"name": "lift high", "height": 0.3}],
    }
    (folder / "log.json").write_text(json.dumps(measurements))
    folder.with_name("run.log").write_text("carried\nplaced\n")
    return check_runs.SimulationRun(folder=folder)


# %% judging a run


@pytest.mark.parametrize(
    ("limits", "shown_value", "is_met"),
    [
        ({"value": "grasps.*.offset", "at_least": -10}, "-12", False),
        ({"value": "grasps.*.offset", "magnitude": True, "at_most": 12}, "12", True),
        ({"value": "grasps.0.offset", "at_most": 3}, "4", False),
        ({"value": "steps.name=lift.height", "at_least": 0.2}, "0.3", True),
        ({"value": "steps.name=place.height", "at_least": 0.2}, "missing", False),
        ({"log_lacks": "dropped"}, "0x", True),
        ({"log_lacks": "carried|placed"}, "2x", False),
    ],
)
def test_the_worst_value_decides(
    check_runs: ModuleType, run, limits: dict, shown_value: str, is_met: bool
):
    expectation = check_runs.Expectation.from_json(data={"name": "expected", **limits})

    assert expectation.judge_run(run=run) == check_runs.Finding(
        shown_value=shown_value, is_met=is_met
    )


def test_a_run_that_stopped_early_meets_nothing(check_runs: ModuleType, tmp_path: Path):
    expectation = check_runs.Expectation.from_json(
        data={"name": "expected", "value": "offset", "at_most": 1}
    )

    finding = expectation.judge_run(run=check_runs.SimulationRun(folder=tmp_path))

    assert not finding.is_met


@pytest.mark.parametrize(("met_count", "is_passed"), [(7, False), (8, True)])
def test_the_needed_share_of_runs_decides(
    check_runs: ModuleType, met_count: int, is_passed: bool
):
    expectation = check_runs.Expectation.from_json(
        data={"name": "expected", "value": "offset", "at_most": 1, "needed": 0.8}
    )
    result = check_runs.ExpectationResult(
        expectation=expectation,
        findings=[
            check_runs.Finding(shown_value="", is_met=i < met_count) for i in range(10)
        ],
    )

    assert result.is_passed == is_passed


# %% invalid input


@pytest.mark.parametrize(
    "entry",
    [
        {"name": "no limit", "value": "offset"},
        {"value": "offset", "at_most": 1},
        {"name": "misspelled", "value": "offset", "at_most": 1, "atleast": 0},
        {"name": "both kinds", "value": "offset", "at_most": 1, "log_lacks": "x"},
    ],
)
def test_an_unclear_expectation_is_refused(check_runs: ModuleType, entry: dict):
    with pytest.raises(check_runs.InvalidExpectationKeys):
        check_runs.Expectation.from_json(data=entry)


def test_a_run_that_does_not_exist_is_refused(check_runs: ModuleType, tmp_path: Path):
    with pytest.raises(check_runs.MissingRun):
        check_runs.SimulationRun(folder=tmp_path / "absent")


def test_the_example_expectations_are_valid(check_runs: ModuleType):
    references = SkillFolder.SIMULATION_TESTS.scripts.parent / "references"
    entries = json.loads((references / "example_expectations.json").read_text())

    names = [check_runs.Expectation.from_json(data=entry).name for entry in entries]

    assert names == [entry["name"] for entry in entries]
