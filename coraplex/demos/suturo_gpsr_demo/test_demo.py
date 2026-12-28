#!/usr/bin/env python
"""
Run the SUTURO GPSR demo without sound, physics and RoboKudo, with stored plans instead
of the plan model.
"""

from __future__ import annotations

# %% imports
import demo

import logging
from dataclasses import dataclass
from pathlib import Path

from coraplex.plans.executors import KinematicallySimulatedPlanExecutor
from cramspeech.execution.step_mapper import StepMapper
from cramspeech.inference.plan_model import PlanModel
from cramspeech.planning_core.exceptions import PlanLanguageError
from cramspeech.planning_core.plan_language import (
    InstructionPlan,
    PlanStep,
    SayToken,
)
from cramspeech.planning_core.world import WorldSnapshot


# %% stored plans
@dataclass(kw_only=True)
class StoredPlans(PlanModel):
    """
    Answers each instruction with the plan stored for it instead of asking a model.
    """

    model_path: Path = Path()
    """
    No file, as no model is loaded.
    """

    plan_texts: dict[str, str]
    """
    The plan for each instruction as the plan model writes it.
    """

    def plan_instruction(
        self, *, instruction: str, snapshot: WorldSnapshot
    ) -> InstructionPlan | PlanLanguageError:
        """
        Differs from :meth:`PlanModel.plan_instruction` in reading :attr:`plan_texts`.
        """
        return InstructionPlan.read_python_text(text=self.plan_texts[instruction])


# %% demonstration
@dataclass(kw_only=True)
class CheckedGpsrDemonstration(demo.GpsrDemonstration):
    """
    Ends the run with an error once the robot cannot do something.
    """

    def perform_step(self, *, step: PlanStep, mapper: StepMapper) -> SayToken | None:
        """
        Differs from :meth:`GpsrDemonstration.perform_step` in not letting the robot give
        up.
        """
        excuse = super().perform_step(step=step, mapper=mapper)
        assert excuse is None, "The robot gave up, see the steps above."
        return excuse


if __name__ == "__main__":
    logging.getLogger().setLevel(logging.INFO)
    CheckedGpsrDemonstration(
        plan_model=StoredPlans(
            plan_texts={
                demo.ExampleInstruction.TIDY_UP_AND_COUNT: """\
navigate(location="cooking_table_1")
find(object="cereal")
pick_up(object="cereal")
navigate(location="trash_can_1")
place(object="cereal", location="trash_can_1")

navigate(location="desk_1")
count(object="cup")
navigate(person="operator")
say(text="<result>")""",
                demo.ExampleInstruction.PUT_AWAY_AND_GREET: """\
navigate(location="desk_1")
find(object="cup")
pick_up(object="cup")
navigate(location="cupboard_1")
place(object="cup", location="cupboard_1")

navigate(person="Robin")
say(text="<greeting>")
say(text="<time>")""",
                demo.ExampleInstruction.FIND_BIGGEST_OBJECT: """\
navigate(location="coffee_table_1")
find(object="object", superlative="biggest")
navigate(person="operator")
say(text="<result>")""",
                demo.ExampleInstruction.SEARCH_AND_BRING: """\
navigate(location="kitchen_island_1")
find(object="milk")
pick_up(object="milk")
navigate(person="operator")
give(object="milk", person="operator")""",
            }
        ),
        speaker=None,
        executor_type=KinematicallySimulatedPlanExecutor,
        mapper_type=demo.LookupStepMapper,
    ).run()
