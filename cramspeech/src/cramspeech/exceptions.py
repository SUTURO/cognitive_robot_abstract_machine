"""
Errors of listening and transcribing: audio at the wrong sample rate, nobody speaking in
time, a background listener entered twice, and a microphone that stopped delivering
audio.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException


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
            "Leave the listener's with statement before entering it again; a second "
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
