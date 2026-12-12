"""
Says sentences on the speaker of this computer.

Importing this module needs neither ROS nor the robot's workspace.
"""

from __future__ import annotations

import shutil
import subprocess
from dataclasses import dataclass

# %% the speaker of this computer


@dataclass(kw_only=True)
class SpeechSynthesizer:
    """
    Says sentences in English on this computer's default speaker through speech-
    dispatcher, offline.
    """

    program: str = "spd-say"
    """
    The command line program of speech-dispatcher that says a sentence.
    """

    language: str = "en"
    """
    Language code of the voice the sentences are said in.
    """

    @property
    def is_installed(self) -> bool:
        """
        Whether this computer has :attr:`program`, which not every one does.
        """
        return shutil.which(self.program) is not None

    def say(self, *, sentence: str) -> bool:
        """
        Say the sentence and return once it has been said, so that sentences said one
        after another do not overlap. :attr:`program` has to be installed.

        :param sentence: What is said.
        :return: Whether :attr:`program` said it; it fails without a sound system, for
            example.
        """
        completed_process = subprocess.run(
            [self.program, "--wait", "--language", self.language, sentence]
        )
        return completed_process.returncode == 0
