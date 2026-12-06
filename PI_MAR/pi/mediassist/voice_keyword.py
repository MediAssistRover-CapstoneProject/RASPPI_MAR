"""Offline wake detectors. Each listening turn owns its decoder and audio history."""
import json
import logging
from functools import lru_cache
from pathlib import Path

from .contracts import StepError


WAKE_WORDS = ("mờ a", "em a")
MODEL_DIR = Path.home() / "mar-models" / "vosk-model-small-vn-0.4"


@lru_cache(maxsize=1)
def _vosk_model(path):
    from vosk import Model
    return Model(str(path))


class VietnameseWake:
    name = "vosk"
    # Four 30 ms ALSA frames. The decoder retains context between blocks.
    block_bytes = 3840

    def __init__(self, path):
        from vosk import KaldiRecognizer
        model = _vosk_model(path)
        for word in ("mờ", "em", "a", "[unk]"):
            if model.vosk_model_find_word(word) < 0:
                raise ValueError("Vietnamese grammar is unavailable")
        alternatives = [s for s in ("em ơi", "em à", "mời anh", "ở đây")
                        if all(model.vosk_model_find_word(w) >= 0 for w in s.split())]
        grammar = json.dumps([*WAKE_WORDS, *alternatives, "[unk]"], ensure_ascii=False)
        self.rec = KaldiRecognizer(model, 16000, grammar)
        self.rec.SetWords(True)
        self.streak = 0
        self.last = ""

    def reset(self):
        self.rec.Reset()
        self.streak = 0
        self.last = ""

    def detect(self, block):
        if self.rec.AcceptWaveform(block):
            result = json.loads(self.rec.Result())
        else:
            phrase = json.loads(self.rec.PartialResult()).get("partial", "")
            self.streak = self.streak + 1 if phrase and phrase == self.last else 1
            self.last = phrase
            # "Em a" and the common address "em à" share a short prefix.
            # Give the vowel time to resolve before finalizing that hypothesis.
            if phrase not in WAKE_WORDS or self.streak < (4 if phrase == "em a" else 2):
                return False
            # Finalize a stable two-word hypothesis without waiting for the
            # normal utterance endpoint. Only the scored final may wake.
            result = json.loads(self.rec.FinalResult())
            self.rec.Reset()
        self.streak = 0
        self.last = ""
        phrase = result.get("text", "")
        words = result.get("result", [])
        return (phrase in WAKE_WORDS and [w.get("word") for w in words] == phrase.split()
                and words[0].get("conf", 0) >= .80 and words[1].get("conf", 0) >= .60)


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


def load_detector(settings):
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
        return VietnameseWake(path)
    except Exception as exc:
        logging.warning("VOICE_WAKE_LOCAL_UNAVAILABLE engine=%s cause=%s fallback=server",
                        engine, type(exc).__name__)
        return None
