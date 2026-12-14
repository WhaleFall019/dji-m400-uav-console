from array import array
import json
from math import isfinite, log10
from pathlib import Path
import re
import subprocess
import sys
import time
from .voice_correction import correct_transcript
from diagnostics.trace import event, span
CODECS = Path("/workspace/m400/app/asr-runtime")
SAMPLE_RATE = 16000
COMMAND = re.compile(
    r"(?P<prefix>请(?:让)?(?:无人机|飞机)?|(?:让)?(?:无人机|飞机))?"
    r"(?P<word>[\u4e00-\u9fff]{2})(?P<ending>[。！!]*)"
)


def match_command(transcript, aliases):
    match = COMMAND.fullmatch("".join(transcript.split()))
    if not match:
        return transcript, []
    word = match["word"]
    action = aliases.get(word)
    if action is None:
        return transcript, []
    corrected = (match["prefix"] or "") + action + match["ending"]
    return corrected, [{"from": word, "to": action}]


class SpeechRecognizer:
    def __init__(self, model_dir):
        vocabulary_path = model_dir / "uav_command_aliases.json"
        if not vocabulary_path.exists():
            vocabulary_path = Path(__file__).with_name("config") / "uav_command_aliases.json"
        vocabulary = json.loads(vocabulary_path.read_text(encoding="utf-8")) if vocabulary_path.exists() else {}
        self.command_aliases = {alias: action for action, aliases in vocabulary.items() for alias in aliases}
        sys.path.insert(0, str(CODECS / "python"))
        import sherpa_onnx

        self.recognizer = sherpa_onnx.OfflineRecognizer.from_paraformer(
            paraformer=str(model_dir / "model.int8.onnx"),
            tokens=str(model_dir / "tokens.txt"),
            num_threads=4, sample_rate=SAMPLE_RATE, provider="cpu",
        )

    def transcribe(self, audio):
        began = time.perf_counter()
        event('asr.start', bytes=len(audio))
        decoded = subprocess.run([
            str(CODECS / "bin/ffmpeg"), "-v", "error", "-nostdin", "-protocol_whitelist", "pipe",
            "-i", "pipe:0", "-map", "0:a:0", "-t", "30",
            "-ac", "1", "-ar", str(SAMPLE_RATE), "-f", "f32le", "pipe:1",
        ], input=audio, capture_output=True, timeout=12)
        if decoded.returncode or not decoded.stdout:
            raise ValueError("音频无法解码，请重新录音或选择常用格式的音频。")
        event('asr.audio_decoded', duration_ms=round((time.perf_counter()-began)*1000,3))
        pcm = array("f")
        pcm.frombytes(decoded.stdout)
        power = sum(value * value for value in pcm) / len(pcm)
        peak = max(map(abs, pcm))
        if not isfinite(power):
            raise ValueError("录音包含无效的音频样本。")
        raw_text = ""
        if peak:
            stream = self.recognizer.create_stream()
            stream.accept_waveform(SAMPLE_RATE, list(pcm))
            with span('asr.inference'):
                self.recognizer.decode_stream(stream)
            raw_text = stream.result.text
        transcript = raw_text.strip()
        matched, corrections = match_command(transcript, self.command_aliases)
        if corrections:
            corrected = matched
        else:
            corrected, corrections = correct_transcript(transcript) if transcript else ("", [])
        elapsed = time.perf_counter() - began
        result = {
            "text": matched,
            "raw_text": raw_text,
            "corrected_text": corrected,
            "corrections": corrections,
            "audio_ms": len(pcm) * 1000 // SAMPLE_RATE,
            "rms_dbfs": round(10 * log10(power), 1) if power > 0 else None,
            "peak_dbfs": round(20 * log10(peak), 1) if peak > 0 else None,
            "elapsed_ms": round(elapsed * 1000),
            "seconds": round(elapsed, 3),
        }
        print("PARAFORMER_ASR " + json.dumps(result, ensure_ascii=False), flush=True)
        event('asr.end', text=raw_text,corrected_text=corrected,corrections=corrections,
              duration_ms=result['elapsed_ms'],audio_ms=result['audio_ms'],rms_dbfs=result['rms_dbfs'],peak_dbfs=result['peak_dbfs'])
        if not peak:
            raise ValueError("录音没有音频信号。")
        if not transcript:
            raise ValueError("没有识别到文字，请靠近麦克风再说一次。")
        return result
