"""
Loading the human-robot interaction demo, which lives in a folder of plain scripts
rather than in the cramspeech package, so its tests can import it.
"""

from __future__ import annotations

# %% Imports
import importlib.util
import sys
from enum import StrEnum
from pathlib import Path
from types import ModuleType


# %% Demo modules
class HumanRobotInteractionDemoModule(StrEnum):
    """
    The script of the human-robot interaction demo, named as it is imported.
    """

    DEMO = "human_robot_interaction_demo"
    """
    The script that holds Toya's way of welcoming guests and starts the demo.
    """

    @property
    def path(self) -> Path:
        """
        :return: The file of the script in the demo folder.
        """
        return (
            Path(__file__).parents[3]
            / "cramspeech"
            / "demo"
            / "human_robot_interaction"
            / "demo.py"
        )

    def load(self) -> ModuleType:
        """
        :return: The module, loaded once and kept in :data:`sys.modules`.
        """
        if self.value in sys.modules:
            return sys.modules[self.value]
        specification = importlib.util.spec_from_file_location(self.value, self.path)
        module = importlib.util.module_from_spec(specification)
        sys.modules[self.value] = module
        specification.loader.exec_module(module)
        return module
