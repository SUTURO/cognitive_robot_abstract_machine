"""
Saying sentences on this computer with a Piper voice, with Piper, the voice repository
and the loudspeaker replaced by stand-ins.
"""

from __future__ import annotations

import json
import shutil

import numpy as np
import pytest
from cramspeech.exceptions import PiperNotInstalled
from cramspeech.piper import (
    PiperCommandLine,
    PiperVoice,
    PiperVoiceFile,
    Speaker,
)

from .dataset.dataset_files import DownloadedVoiceFile
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from .dataset.stand_ins import (
        LoudspeakerKeepingWhatItPlays,
        PiperAnsweringWithFixedAudio,
        VoiceRepositoryServingTestFiles,
    )


# %% Saying a sentence
def test_say_plays_what_piper_speaks(
    piper_voice_repository: VoiceRepositoryServingTestFiles,
    piper_program: PiperAnsweringWithFixedAudio,
    loudspeaker: LoudspeakerKeepingWhatItPlays,
) -> None:
    """
    The sentence goes to Piper with the voice's model, and the audio Piper returns is
    played at the voice's sample rate before :meth:`Speaker.say` returns.
    """
    speaker = Speaker()

    text = "I see a cup."

    speaker.say(text=text)

    [(command, sentence)] = piper_program.calls
    [(samples, sample_rate)] = loudspeaker.played
    voice = json.loads(DownloadedVoiceFile.CONFIGURATION.read_text())
    assert command == [
        PiperCommandLine.PROGRAM,
        PiperCommandLine.MODEL,
        str(DownloadedVoiceFile.MODEL),
        PiperCommandLine.RAW_OUTPUT,
    ]
    assert sentence == text.encode()
    assert np.array_equal(samples, piper_program.samples)
    assert sample_rate == voice["audio"]["sample_rate"]
    assert loudspeaker.waited


def test_say_raises_when_piper_is_not_installed(
    monkeypatch: pytest.MonkeyPatch,
    piper_voice_repository: VoiceRepositoryServingTestFiles,
    piper_program: PiperAnsweringWithFixedAudio,
    loudspeaker: LoudspeakerKeepingWhatItPlays,
) -> None:
    """
    Without a ``piper`` program on the ``PATH``, :meth:`Speaker.say` raises
    :class:`PiperNotInstalled` before it runs anything or plays anything.
    """
    monkeypatch.setattr(shutil, "which", lambda program: None)

    with pytest.raises(PiperNotInstalled):
        Speaker().say(text="I see a cup.")

    assert piper_program.calls == []
    assert loudspeaker.played == []


# %% Downloading a voice
def test_voice_downloads_its_two_files_from_the_voice_repository(
    piper_voice_repository: VoiceRepositoryServingTestFiles,
) -> None:
    """
    A voice's model and configuration are requested at the places the voice repository
    keeps them.
    """
    PiperVoice.JENNY.download(file=PiperVoiceFile.MODEL)
    PiperVoice.JENNY.download(file=PiperVoiceFile.CONFIGURATION)

    assert piper_voice_repository.requests == [
        (
            PiperVoice.repository,
            "en/en_GB/jenny_dioco/medium/en_GB-jenny_dioco-medium.onnx",
        ),
        (
            PiperVoice.repository,
            "en/en_GB/jenny_dioco/medium/en_GB-jenny_dioco-medium.onnx.json",
        ),
    ]
