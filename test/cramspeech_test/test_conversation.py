"""
Hearing a person's answer without taking the robot's own voice for it, and listening on
one microphone stream until the room goes quiet.
"""

from __future__ import annotations

import pytest
import sounddevice
from cramspeech.conversation import Conversation, LoudspeakerVoice, OwnSpeechFilter
from cramspeech.microphone import Microphone, Recording
from cramspeech.speech_recognizer import SpeechDetector, SpeechRecognizer
from cramspeech.transcription import Transcript
from typing_extensions import Callable

from .dataset.conversation_stand_ins import (
    LoudspeakerNotingMutes,
    RecognizerHearingScriptedTurns,
    VoiceWritingDownSentences,
)
from .dataset.non_speech import NonSpeechRecording, NonSpeechSound, SoundSequence
from .dataset.stand_ins import (
    ModelReturningSegments,
    PiperAnsweringWithFixedAudio,
    ReplayingInputDevice,
    VoiceRepositoryServingTestFiles,
)


# %% Fixtures
@pytest.fixture
def question() -> str:
    """
    A question the robot asks a guest.
    """
    return "Hi, I'm Toya, nice to meet you. What's your name and what is your favourite drink?"


@pytest.fixture
def own_speech_filter() -> OwnSpeechFilter:
    """
    A filter with the default share of the robot's words that marks its own speech.
    """
    return OwnSpeechFilter()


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
    assert microphone.begun_mute_count == microphone.ended_mute_count
    assert spoken == sentence.encode()


# %% Own speech
def test_own_sentence_heard_back_leaves_nothing(
    own_speech_filter: OwnSpeechFilter, question: str
) -> None:
    """
    The robot's sentence, misheard a little, is entirely the robot's own speech.
    """
    heard = "Hi I am Toya, nice to meet you. What's your name and what's your favorite drink?"

    assert own_speech_filter.remove_own_speech(heard=heard, spoken=question) == ""


def test_answer_after_own_sentence_is_kept(
    own_speech_filter: OwnSpeechFilter, question: str
) -> None:
    """
    When the guest answered without a pause, only the guest's words remain.
    """
    heard = f"{question} I'm Anna and I like iced tea."

    remaining = own_speech_filter.remove_own_speech(heard=heard, spoken=question)

    assert remaining == "I'm Anna and I like iced tea"


def test_answer_repeating_words_of_the_question_is_kept(
    own_speech_filter: OwnSpeechFilter, question: str
) -> None:
    """
    An answer that shares a few words with the question is still the guest's.
    """
    heard = "My name is Anna and my favourite drink is cola."

    assert own_speech_filter.remove_own_speech(heard=heard, spoken=question) == heard


@pytest.mark.parametrize(
    "heard",
    [
        "Hi, I am Toya, nice to meet you.",
        "What's your name and what is your favorite drink?",
        "Once your name, and what is your favorite drink?",
        "favorite dream",
    ],
)
def test_misheard_piece_of_own_sentence_leaves_nothing(
    own_speech_filter: OwnSpeechFilter, question: str, heard: str
) -> None:
    """
    The microphone may hear the robot's sentence split at a pause and partly misheard;
    each piece is still the robot's own speech.
    """
    assert own_speech_filter.remove_own_speech(heard=heard, spoken=question) == ""


@pytest.mark.parametrize(
    "heard",
    ["My name is Anna.", "Anna, cola.", "Cola.", "I'm Ben and my favourite is milk."],
)
def test_short_answer_is_kept(
    own_speech_filter: OwnSpeechFilter, question: str, heard: str
) -> None:
    """
    A short answer is the guest's, even when it shares a word with the question.
    """
    assert own_speech_filter.remove_own_speech(heard=heard, spoken=question) == heard


def test_answer_after_misheard_own_sentence_is_kept(
    own_speech_filter: OwnSpeechFilter, question: str
) -> None:
    """
    The robot's sentence misheard is still recognized in front of the guest's answer.
    """
    heard = (
        "Hi I am Toya, nice to meet you, what's your name and what is your favorite "
        "drink? I'm Anna and I like iced tea."
    )

    remaining = own_speech_filter.remove_own_speech(heard=heard, spoken=question)

    assert remaining == "I'm Anna and I like iced tea"


def test_answer_is_heard_after_pieces_of_own_voice(question: str) -> None:
    """
    Pieces of the robot's voice heard first are skipped, and the guest's answer after
    them is returned.
    """
    answer = "I'm Anna and I like iced tea."
    conversation = conversation_hearing(
        turns=[["Hi, I am Toya, nice to meet you.", "favorite dream", answer]]
    )
    conversation.say(sentences=[question])

    assert conversation.hear_answer(timeout=5.0) == answer


# %% Conversation
def test_saying_several_sentences_speaks_them_as_one_text() -> None:
    """
    The sentences of one turn reach the voice at once, in order.
    """
    conversation = conversation_hearing(turns=[])
    sentences = ["Nice to meet you, Anna.", "I will wait here for the next guest."]

    conversation.say(sentences=sentences)

    assert conversation.voice.sentences == [" ".join(sentences)]


def test_answer_skips_the_robots_own_voice(question: str) -> None:
    """
    The robot's question picked up by the microphone is not taken for the answer.
    """
    answer = "I'm Anna and I like iced tea."
    conversation = conversation_hearing(turns=[[question, answer]])
    conversation.say(sentences=[question])

    assert conversation.hear_answer(timeout=5.0) == answer


def test_no_answer_until_quiet_is_none(question: str) -> None:
    """
    Hearing only the robot's own voice and then silence means nobody answered.
    """
    conversation = conversation_hearing(turns=[[question]])
    conversation.say(sentences=[question])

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
