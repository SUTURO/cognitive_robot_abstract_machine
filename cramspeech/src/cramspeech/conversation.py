"""
Talking with a person: saying sentences, and hearing the person's answers without
mistaking the robot's own voice, picked up by the microphone, for them.
"""

from __future__ import annotations

import re
from abc import ABC, abstractmethod
from contextlib import closing
from dataclasses import dataclass, field
from difflib import SequenceMatcher, get_close_matches

from krrood.patterns.classproperty import classproperty

from cramspeech.microphone import Microphone
from cramspeech.piper import Speaker
from cramspeech.speech_recognizer import SpeechRecognizer


# %% Voice
@dataclass(kw_only=True)
class Voice(ABC):
    """
    Says sentences out loud.
    """

    @abstractmethod
    def say(self, *, sentence: str) -> None:
        """
        Start saying *sentence*; it may still be spoken after this returns.

        :param sentence: The text to say.
        """


@dataclass(kw_only=True)
class LoudspeakerVoice(Voice):
    """
    Says sentences on this computer's loudspeaker with a Piper voice, the microphone
    muted meanwhile so the robot never hears itself.
    """

    speaker: Speaker = field(default_factory=Speaker)
    """
    Speaks the sentences.
    """

    microphone: Microphone
    """
    The microphone that is muted while a sentence is spoken.
    """

    def say(self, *, sentence: str) -> None:
        """
        Say *sentence* and return once it has been played.

        :raises PiperNotInstalled: When no ``piper`` program is on the ``PATH``.
        """
        with self.microphone.mute():
            self.speaker.say(text=sentence)


# %% Own speech
@dataclass(kw_only=True)
class OwnSpeechFilter:
    """
    Removes the robot's own sentence, whole or a misheard piece of it, from a transcript
    of what the microphone heard after the robot said it.
    """

    minimum_matched_share: float = 0.6
    """
    Share of the robot's words, between 0 and 1, that must be found in a transcript for
    it to count as starting with the robot's sentence.
    """

    minimum_piece_similarity: float = 0.8
    """
    Similarity of the letters, between 0 and 1, from which a transcript counts as a
    misheard piece of the robot's sentence.
    """

    minimum_word_similarity: float = 0.8
    """
    Similarity of the letters, between 0 and 1, from which a heard word counts as a word
    of the robot's sentence spelled differently, such as *favorite* for *favourite*.
    """

    @classproperty
    def word_pattern(cls) -> re.Pattern[str]:
        """
        :return: What counts as one word when transcripts are compared.
        """
        return re.compile(r"[\w']+")

    def remove_own_speech(self, *, heard: str, spoken: str) -> str:
        """
        :param heard: The transcript of what the microphone heard.
        :param spoken: The sentence the robot said before.
        :return: Nothing if *heard* is a piece of the robot's sentence; the words heard
            after the robot's sentence if *heard* starts with it; otherwise *heard*
            unchanged.
        """
        heard_words = self.word_pattern.findall(heard)
        spoken_words = [word.lower() for word in self.word_pattern.findall(spoken)]
        compared_words = [
            self.spoken_spelling(word=word, spoken_words=spoken_words)
            for word in heard_words
        ]
        if self.is_piece_of_sentence(words=compared_words, sentence=spoken_words):
            return ""
        matcher = SequenceMatcher(a=spoken_words, b=compared_words, autojunk=False)
        matches = [match for match in matcher.get_matching_blocks() if match.size > 0]
        matched_word_count = sum(match.size for match in matches)
        if matched_word_count < self.minimum_matched_share * len(spoken_words):
            return heard
        end_of_own_speech = max(match.b + match.size for match in matches)
        return " ".join(heard_words[end_of_own_speech:])

    def spoken_spelling(self, *, word: str, spoken_words: list[str]) -> str:
        """
        :param word: A heard word.
        :param spoken_words: The robot's words, in lower case.
        :return: The robot's word that *word* is a different spelling of, otherwise
            *word* in lower case.
        """
        close_words = get_close_matches(
            word.lower(), spoken_words, n=1, cutoff=self.minimum_word_similarity
        )
        return close_words[0] if close_words else word.lower()

    def is_piece_of_sentence(self, *, words: list[str], sentence: list[str]) -> bool:
        """
        :param words: The heard words, in lower case.
        :param sentence: The robot's words, in lower case.
        :return: Whether the heard words sound like a run of about as many words within
            the robot's sentence; words longer than the sentence never do.
        """
        if not words:
            return False
        heard_text = " ".join(words)
        run_lengths = range(max(1, len(words) - 1), len(words) + 2)
        return any(
            SequenceMatcher(
                a=heard_text, b=" ".join(sentence[start : start + length])
            ).ratio()
            >= self.minimum_piece_similarity
            for length in run_lengths
            for start in range(len(sentence) - length + 1)
        )


# %% Conversation
@dataclass(kw_only=True)
class Conversation:
    """
    A spoken exchange in turns: the robot says something, then hears the answer.
    """

    voice: Voice
    """
    Says the robot's sentences.
    """

    recognizer: SpeechRecognizer
    """
    Hears and transcribes what is said.
    """

    own_speech_filter: OwnSpeechFilter = field(default_factory=OwnSpeechFilter)
    """
    Keeps the robot's own voice out of the answers.
    """

    unanswered_texts: list[str] = field(default_factory=list)
    """
    What the robot said since it last heard an answer, which the microphone may still
    pick up.
    """

    def say(self, *, sentences: list[str]) -> None:
        """
        Say *sentences* as one text, so they are spoken in order without a break.

        :param sentences: The sentences to say, in order.
        """
        text = " ".join(sentences)
        self.voice.say(sentence=text)
        self.unanswered_texts.append(text)

    def hear_answer(self, *, timeout: float) -> str | None:
        """
        Listen for what somebody other than the robot says.

        :param timeout: Seconds of audio without speech starting, after the start or
            after the robot's own voice, after which nobody answered.
        :return: The words of the first utterance that holds more than the robot's own
            speech, ``None`` when nobody answered.
        :raises MicrophoneStopped: When the microphone stops delivering audio.
        """
        transcripts = self.recognizer.hear_utterances_until_quiet(timeout=timeout)
        with closing(transcripts):
            for transcript in transcripts:
                answer = transcript.text
                for own_text in self.unanswered_texts:
                    answer = self.own_speech_filter.remove_own_speech(
                        heard=answer, spoken=own_text
                    )
                if answer:
                    self.unanswered_texts.clear()
                    return answer
        self.unanswered_texts.clear()
        return None
