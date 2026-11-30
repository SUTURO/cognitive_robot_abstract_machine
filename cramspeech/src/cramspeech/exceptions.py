"""
Errors of listening, transcribing, speaking and talking: audio at the wrong sample rate,
nobody speaking in time, a background listener entered twice, a microphone that stopped
delivering audio, Piper or the robot's voice messages missing from the computer, and a
guest the robot could not understand.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from cramspeech.inference.introduction_model import GuestDetail


# %% Transcription
@dataclass(kw_only=True)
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
@dataclass(kw_only=True)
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


@dataclass(kw_only=True)
class AlreadyListening(DataclassException):
    """
    Raised when a background listener that already listens is entered again.
    """

    def error_message(self) -> str:
        return "The background listener is already listening."

    def suggest_correction(self) -> str:
        return (
            "Leave the listener's with statement before entering it again. A second "
            "listener on the same microphone would hear every sentence twice."
        )


# %% Microphone
@dataclass(kw_only=True)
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


@dataclass(kw_only=True)
class DeviceSampleRateNotMultiple(DataclassException):
    """
    Raised when an input device's sample rate is no whole multiple of the requested one.
    """

    device_sample_rate: int
    """
    Samples per second the input device records at, in hertz.
    """

    sample_rate: int
    """
    Samples per second requested, in hertz.
    """

    def error_message(self) -> str:
        return (
            f"The input device records at {self.device_sample_rate} Hz, which is no "
            f"whole multiple of the requested {self.sample_rate} Hz."
        )

    def suggest_correction(self) -> str:
        return (
            f"Set device_sample_rate to a multiple of {self.sample_rate} Hz that the "
            "device records at, such as 48000 Hz for 16000 Hz."
        )


# %% Speaking
@dataclass(kw_only=True)
class PiperNotInstalled(DataclassException):
    """
    Raised when a sentence is to be spoken but no ``piper`` program is on the ``PATH``.
    """

    program: str
    """
    The name of the program that was looked for.
    """

    def error_message(self) -> str:
        return f"The program {self.program!r} is not on the PATH."

    def suggest_correction(self) -> str:
        return (
            "Install Piper with `uv tool install piper-tts` and make sure "
            f"{self.program!r} is on the PATH."
        )


@dataclass(kw_only=True)
class RobotVoiceMessagesUnavailable(DataclassException):
    """
    Raised when the message package of the robot's speech engine cannot be found.
    """

    message_type: str
    """
    The message type the robot's speech engine reads its sentences in.
    """

    def error_message(self) -> str:
        return (
            f"Speaking through the robot's voice needs the message type "
            f"{self.message_type}."
        )

    def suggest_correction(self) -> str:
        return (
            "Source the robot's ROS workspace, e.g. ~/hsr_core/install/setup.bash, or "
            "choose another voice."
        )


# %% HumanRobotInteraction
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
