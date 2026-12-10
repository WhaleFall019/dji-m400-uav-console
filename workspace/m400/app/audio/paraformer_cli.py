"""Record one utterance from the Manifold microphone and print its transcription."""

import argparse
import json
import struct
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen


SERVER = "http://127.0.0.1:18092"


def record(seconds):
    request = Request(SERVER + "/api/m4e/microphone", data=b"", headers={"Origin": SERVER})
    with urlopen(request, timeout=8) as response:
        rate = int(response.headers["X-Audio-Sample-Rate"])
        audio_format = response.headers.get("X-Audio-Format", "s16le")
        wave_type, width = {"f32le": (3, 4), "s16le": (1, 2)}[audio_format]
        print(f"正在录音 {seconds} 秒，请说话。", flush=True)
        expected = seconds * rate * width
        pcm = response.read(expected)
    if len(pcm) != expected:
        raise ValueError(f"录音中断，只收到 {len(pcm) / (rate * width):.2f} 秒音频。")
    if not any(pcm):
        raise ValueError("录音没有音频信号。")
    header = struct.pack(
        "<4sI4s4sIHHIIHH4sI", b"RIFF", 36 + expected, b"WAVE", b"fmt ", 16,
        wave_type, 1, rate, rate * width, width, width * 8, b"data", expected,
    )
    return header + pcm


def main():
    parser = argparse.ArgumentParser(description="用妙算上的 DJI Mic 3 录音并运行 Paraformer。")
    parser.add_argument("--seconds", type=int, choices=range(1, 16), default=5)
    args = parser.parse_args()
    try:
        wav = record(args.seconds)
        request = Request(SERVER + "/api/transcribe", data=wav, headers={"Content-Type": "audio/wav"})
        with urlopen(request, timeout=15) as response:
            result = json.load(response)
        print("Paraformer 原文　" + result["raw_text"])
        if result["corrected_text"] != result["raw_text"]:
            print("词表修正　" + result["corrected_text"])
    except HTTPError as error:
        try:
            message = json.load(error)["error"]
        except (KeyError, ValueError):
            message = str(error)
        parser.exit(1, message + "\n")
    except (KeyError, TypeError, URLError, ValueError, OSError) as error:
        parser.exit(1, str(error) + "\n")


if __name__ == "__main__":
    main()
