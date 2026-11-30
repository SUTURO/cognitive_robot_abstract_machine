"""
Errors of listening, transcribing and talking: audio at the wrong sample rate, nobody
speaking in time, a microphone that stopped delivering audio, and a guest the robot
could not understand.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from cramspeech.inference.introduction_model import GuestDetail


# %% Transcription
@dataclass
class SampleRateMismatch(DataclassException):
    """
    Raised when a recording reaches a model at a sample rate the model does not take.
    """

    recording_sample_rate: int
    """
    Samples per second of the recording, in hertz.
    """

    model_sample_rate: int
    """
    Samples per second the model takes, in hertz.
    """

    def error_message(self) -> str:
        return (
            f"The recording has {self.recording_sample_rate} Hz, but the model takes "
            f"{self.model_sample_rate} Hz."
        )

    def suggest_correction(self) -> str:
        return f"Record at {self.model_sample_rate} Hz, the sample_rate of the model's class."


# %% Listening
@dataclass
class NothingHeard(DataclassException):
    """
    Raised when nobody starts speaking while the microphone is listening.
    """

    timeout: float
    """
    Seconds of audio listened to without any speech starting.
    """

    def error_message(self) -> str:
        return f"Nobody started speaking within {self.timeout} s."

    def suggest_correction(self) -> str:
        return (
            "Speak while the microphone listens, allow a longer timeout, or check that "
            "the microphone's device is the input being spoken into."
        )


# %% Microphone
@dataclass
class MicrophoneStopped(DataclassException):
    """
    Raised when an input device stops delivering audio while it is being listened to.
    """

    device: int | str | None
    """
    The input device as :attr:`cramspeech.microphone.Microphone.device` names it.
    """

    def error_message(self) -> str:
        return f"The input device {self.device!r} stopped delivering audio."

    def suggest_correction(self) -> str:
        return (
            "Check that the device is still connected and that no other program holds "
            "it, then listen again."
        )


# %% Receptionist
@dataclass(kw_only=True)
class GuestNotUnderstood(DataclassException):
    """
    Raised when a guest has still not told the robot all it asks for after every
    question it may ask.
    """

    missing_details: list[GuestDetail]
    """
    What the guest has not told the robot.
    """

    question_count: int
    """
    How many questions the robot asked the guest.
    """

    def error_message(self) -> str:
        details = ", ".join(
            detail.name.lower().replace("_", " ") for detail in self.missing_details
        )
        return (
            f"After {self.question_count} questions the guest's {details} is still "
            f"unknown."
        )

    def suggest_correction(self) -> str:
        return (
            "Check that the guest speaks into the microphone, or allow more questions "
            "or a longer answer timeout."
        )
