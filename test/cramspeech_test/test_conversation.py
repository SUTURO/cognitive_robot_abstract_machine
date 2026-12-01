"""
Saying sentences with the microphone muted, hearing a person's answer, and listening on
one microphone stream until the room goes quiet.
"""

from __future__ import annotations

import pytest
import sounddevice
from cramspeech.microphone import Microphone, Recording
from cramspeech.speech_recognizer import SpeechDetector, SpeechRecognizer
from cramspeech.transcription import Transcript
from typing_extensions import Callable

from .dataset.conversation_stand_ins import (
    LoudspeakerNotingMutes,
    is_muted,
    RecognizerHearingScriptedTurns,
    VoiceWritingDownSentences,
)
from .dataset.demo_modules import HumanRobotInteractionDemoModule
from .dataset.non_speech import NonSpeechRecording, NonSpeechSound, SoundSequence
from .dataset.stand_ins import (
    ModelReturningSegments,
    PiperAnsweringWithFixedAudio,
    ReplayingInputDevice,
    VoiceRepositoryServingTestFiles,
)


demo = HumanRobotInteractionDemoModule.DEMO.load()
Conversation = demo.Conversation
LoudspeakerVoice = demo.LoudspeakerVoice


# %% Fixtures
def conversation_hearing(turns: list[list[str]]) -> Conversation:
    """
    :param turns: Per listening, the text of each utterance heard.
    :return: A conversation that writes down what it says and hears *turns*.
    """
    return Conversation(
        voice=VoiceWritingDownSentences(),
        recognizer=RecognizerHearingScriptedTurns(turns=turns),
    )


# %% Loudspeaker voice
def test_loudspeaker_voice_mutes_the_microphone_while_speaking(
    piper_voice_repository: VoiceRepositoryServingTestFiles,
    piper_program: PiperAnsweringWithFixedAudio,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """
    The microphone is muted while the sentence plays and unmuted once it has played.
    """
    microphone = Microphone()
    loudspeaker = LoudspeakerNotingMutes(microphone=microphone)
    monkeypatch.setattr(sounddevice, "play", loudspeaker.play)
    monkeypatch.setattr(sounddevice, "wait", loudspeaker.wait)
    sentence = "Hi, I'm Toya."

    LoudspeakerVoice(microphone=microphone).say(sentence=sentence)

    [(_, spoken)] = piper_program.calls
    assert loudspeaker.muted_while_playing == [True]
    assert not is_muted(microphone)
    assert spoken == sentence.encode()


# %% Conversation
def test_saying_several_sentences_speaks_them_as_one_text() -> None:
    """
    The sentences of one turn reach the voice at once, in order.
    """
    conversation = conversation_hearing(turns=[])
    sentences = ["Nice to meet you, Anna.", "I will wait here for the next guest."]

    conversation.say(sentences=sentences)

    assert conversation.voice.sentences == [" ".join(sentences)]


def test_first_sentence_with_words_is_the_answer() -> None:
    """
    The robot is muted while it speaks, so the first sentence heard is the guest's.
    """
    answer = "I'm Anna and I like iced tea."
    conversation = conversation_hearing(turns=[[answer, "Thank you."]])

    assert conversation.hear_answer(timeout=5.0) == answer


def test_no_answer_until_quiet_is_none() -> None:
    """
    Silence until the timeout means nobody answered.
    """
    conversation = conversation_hearing(turns=[[]])

    assert conversation.hear_answer(timeout=5.0) is None


def test_empty_transcripts_are_no_answer() -> None:
    """
    An utterance Whisper found no words in, such as a cough, is skipped.
    """
    conversation = conversation_hearing(turns=[["", "Anna"]])

    assert conversation.hear_answer(timeout=5.0) == "Anna"


# %% Listening until quiet
def test_listening_ends_when_nobody_speaks_within_the_timeout(
    recognizer_hearing_every_sound: SpeechRecognizer,
    replay_through_the_microphone: Callable[[Recording], ReplayingInputDevice],
) -> None:
    """
    Silence for longer than the timeout ends listening without an error, and the stream
    is closed.
    """
    device = replay_through_the_microphone(
        NonSpeechRecording(sound=NonSpeechSound.SILENCE, duration=3.0).recording(
            sample_rate=SpeechDetector.sample_rate
        )
    )

    transcripts = list(
        recognizer_hearing_every_sound.hear_utterances_until_quiet(timeout=1.0)
    )

    assert transcripts == []
    assert not device.is_open


def test_utterances_until_quiet_are_heard_on_one_stream(
    recognizer_hearing_every_sound: SpeechRecognizer,
    model_hearing_a_request: ModelReturningSegments,
    silence_then_speech_then_pause: SoundSequence,
    frame_duration: float,
    replay_through_the_microphone: Callable[[Recording], ReplayingInputDevice],
) -> None:
    """
    Two utterances, each starting within the timeout of the one before, are both heard
    without reopening the microphone.
    """
    silence, speech, pause = silence_then_speech_then_pause.sounds
    long_silence = NonSpeechRecording(
        sound=NonSpeechSound.SILENCE, duration=200 * frame_duration
    )
    device = replay_through_the_microphone(
        SoundSequence(
            sounds=[silence, speech, pause, speech, pause, long_silence]
        ).recording(sample_rate=SpeechDetector.sample_rate)
    )

    transcripts = list(
        recognizer_hearing_every_sound.hear_utterances_until_quiet(timeout=2.0)
    )

    assert transcripts == 2 * [Transcript(text=model_hearing_a_request.texts[0])]
    assert len(device.requests) == 1
