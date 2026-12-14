"""Offline wake detectors. Each listening turn owns its decoder and audio history."""
import json
import logging
from enum import Enum
from functools import lru_cache
from pathlib import Path

from .contracts import StepError


WAKE_WORDS = ("mờ a", "em a")
MODEL_DIR = Path.home() / "mar-models" / "vosk-model-small-vn-0.4"


class VoiceTrigger(Enum):
    CHAT = 'CHAT'
    SOS = 'SOS'
    SOS_QUESTION = 'SOS_QUESTION'
    SOS_DECLINED = 'SOS_DECLINED'


_PRONOUNS = ('tôi', 'em', 'cháu', 'con')
_DIRECT_SOS = ('cứu với', 'gọi cấp cứu', 'gọi cấp cứu với',
               *(f'cứu {pronoun}{suffix}' for pronoun in _PRONOUNS for suffix in ('', ' với')),
               *(f'gọi cấp cứu giúp {pronoun}' for pronoun in _PRONOUNS))
_SOS_QUESTIONS = tuple(f'{pronoun} đau {word}' for pronoun in _PRONOUNS for word in ('quá', 'lắm')) + (
    'giúp tôi với', 'giúp em với', 'giúp cháu với', 'giúp con với')
_SOS_YES = ('có', 'có ạ', 'vâng', 'dạ có', 'dạ vâng', 'vâng ạ', 'đúng rồi',
            'đồng ý', 'xác nhận', 'gọi giúp tôi')
_SOS_NO = ('không', 'không ạ', 'không cần', 'không gọi', 'hủy', 'thôi')
_SOS_DISTRACTORS = ('phòng cấp cứu ở đâu', 'khoa cấp cứu ở đâu', 'làm sao để gọi cấp cứu',
                    'đừng gọi cấp cứu', 'không cần cấp cứu', 'không cần cứu tôi',
                    'tôi không đau', 'em không đau', 'cứu hộ', 'đang gọi cấp cứu')


@lru_cache(maxsize=1)
def _vosk_model(path):
    from vosk import Model
    return Model(str(path))


class VietnameseWake:
    name = "vosk"
    # Four 30 ms ALSA frames. The decoder retains context between blocks.
    block_bytes = 3840

    def __init__(self, path, *, sos=False, confirmation=False):
        from vosk import KaldiRecognizer
        model = _vosk_model(path)
        for word in ("mờ", "em", "a", "[unk]"):
            if model.vosk_model_find_word(word) < 0:
                raise ValueError("Vietnamese grammar is unavailable")
        triggers = {} if confirmation else dict.fromkeys(WAKE_WORDS, VoiceTrigger.CHAT)
        alternatives = ['em ơi', 'em à', 'mời anh', 'ở đây']
        sos_phrases = {}
        if sos or confirmation:
            sos_phrases.update(dict.fromkeys(_DIRECT_SOS, VoiceTrigger.SOS))
            if confirmation:
                sos_phrases.update(dict.fromkeys(_SOS_YES, VoiceTrigger.SOS))
                sos_phrases.update(dict.fromkeys(_SOS_NO, VoiceTrigger.SOS_DECLINED))
            else:
                sos_phrases.update(dict.fromkeys(_SOS_QUESTIONS, VoiceTrigger.SOS_QUESTION))
            alternatives.extend(_SOS_DISTRACTORS)
        supported = {phrase: kind for phrase, kind in sos_phrases.items()
                     if all(model.vosk_model_find_word(word) >= 0 for word in phrase.split())}
        if len(supported) < len(sos_phrases):
            logging.warning('VOICE_SOS_VOSK_VOCABULARY available=%d total=%d confirmation=%s',
                            len(supported), len(sos_phrases), confirmation)
        triggers.update(supported)
        alternatives = [phrase for phrase in alternatives
                        if all(model.vosk_model_find_word(word) >= 0 for word in phrase.split())]
        self.triggers = triggers
        grammar = json.dumps([*triggers, *alternatives, '[unk]'], ensure_ascii=False)
        self.rec = KaldiRecognizer(model, 16000, grammar)
        self.rec.SetWords(True)
        self.decision = None
        self.streak = 0
        self.last = ""

    def reset(self):
        self.rec.Reset()
        self.streak = 0
        self.last = ""

    def detect(self, block, *, end_of_speech=False):
        self.decision = None
        if self.rec.AcceptWaveform(block):
            result = json.loads(self.rec.Result())
        elif end_of_speech:
            result = json.loads(self.rec.FinalResult())
            self.rec.Reset()
        else:
            phrase = json.loads(self.rec.PartialResult()).get("partial", "")
            self.streak = self.streak + 1 if phrase and phrase == self.last else 1
            self.last = phrase
            # "Em a" and the common address "em à" share a short prefix.
            # Give the vowel time to resolve before finalizing that hypothesis.
            if self.triggers.get(phrase) is not VoiceTrigger.CHAT or self.streak < (4 if phrase == 'em a' else 2):
                return None
            # Finalize a stable two-word hypothesis without waiting for the
            # normal utterance endpoint. Only the scored final may wake.
            result = json.loads(self.rec.FinalResult())
            self.rec.Reset()
        self.streak = 0
        self.last = ""
        phrase = result.get("text", "")
        words = result.get("result", [])
        trigger = self.triggers.get(phrase)
        if trigger is None:
            self.decision = 'NO_PHRASE_MATCH' if phrase else 'EMPTY'
            return None
        if [word.get('word') for word in words] != phrase.split():
            self.decision = 'WORD_ALIGNMENT'
            return None
        if trigger is VoiceTrigger.CHAT:
            if not words[0].get('conf', 0) >= .80:
                self.decision = 'LOW_FIRST_WORD'
                return None
            if not words[1].get('conf', 0) >= .60:
                self.decision = 'LOW_SECOND_WORD'
                return None
            return trigger
        # A partial SOS hypothesis can still be part of a question or a negation.
        if phrase in _DIRECT_SOS:
            # Require a confident emergency keyword even when a soft pronoun
            # or the final particle is less distinct.
            return trigger if all(word.get('conf', 0) >= (.85 if word['word'] in ('cứu','cấp') else .72)
                                  for word in words) else None
        threshold = .85 if len(words) == 1 else .80
        return trigger if all(word.get('conf', 0) >= threshold for word in words) else None


class NeuralWake:
    name = "openwakeword"
    block_bytes = 2560  # 80 ms, 1280 signed int16 samples

    def __init__(self, path, threshold):
        import numpy as np
        from openwakeword.model import Model
        self.np = np
        self.model = Model(wakeword_models=[str(path)], inference_framework="onnx")
        self.threshold = threshold
        self.hits = 0

    def reset(self):
        self.model.reset()
        self.hits = 0

    def detect(self, block):
        scores = self.model.predict(self.np.frombuffer(block, dtype="<i2"))
        self.hits = self.hits + 1 if max(scores.values(), default=0.) >= self.threshold else 0
        return self.hits >= 2


def load_detector(settings, *, sos=False, confirmation=False):
    engine = settings.get("local_engine", "auto")
    if engine not in ("auto", "vosk", "openwakeword", "server"):
        raise StepError("VOICE_WAKE_CONFIG_INVALID", "local_engine")
    if engine == "server":
        return None
    if engine == "auto" and settings.get("phrase", "M A").casefold().strip() != "m a":
        return None
    threshold = settings.get("keyword_threshold", .65)
    if type(threshold) not in (float, int) or not 0 < threshold < 1:
        raise StepError("VOICE_WAKE_CONFIG_INVALID", "keyword_threshold")
    model_path = settings.get("keyword_model")
    if model_path is not None and (not isinstance(model_path, str) or not model_path.strip()):
        raise StepError("VOICE_WAKE_CONFIG_INVALID", "keyword_model")
    path = Path(model_path).expanduser() if model_path else MODEL_DIR
    try:
        if engine == "openwakeword":
            if not path.is_file() or path.suffix.lower() != ".onnx":
                raise FileNotFoundError("Custom ONNX keyword model required")
            return NeuralWake(path, threshold)
        if not path.is_dir():
            raise FileNotFoundError("Vietnamese Vosk model required")
        return VietnameseWake(path, sos=sos, confirmation=confirmation)
    except Exception as exc:
        logging.warning("VOICE_WAKE_LOCAL_UNAVAILABLE engine=%s cause=%s fallback=server",
                        engine, type(exc).__name__)
        return None
