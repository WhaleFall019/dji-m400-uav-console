#!/usr/bin/env python3
"""Keep a Mic 3 recording and transcription test running on Manifold."""
import argparse
from array import array
from collections import deque
from datetime import datetime
import fcntl
import io
import json
import math
import os
from pathlib import Path
from queue import Full, Queue
import signal
import subprocess
import sys
import tempfile
from threading import Event, Thread
from time import monotonic
import wave


PROJECT = Path(__file__).resolve().parent
TEST_DIR = PROJECT / "mic3-test"
EVENTS = TEST_DIR / "events.jsonl"
CONTAINER = "m400-mic3-listener"
IMAGE = "m4e-runtime:22.04-cuda11.4-r2"
WORKER = "/workspace/m400/listen_mic3.py"
RATE = 48000
BLOCKS_PER_SECOND = 40
SAMPLES_PER_BLOCK = RATE // BLOCKS_PER_SECOND
STOP = Event()


def log(event, **fields):
    timestamp = datetime.now().astimezone().isoformat(timespec="seconds")
    line = json.dumps(dict(time=timestamp, event=event, **fields), ensure_ascii=False) + "\n"
    with open(EVENTS, "a", encoding="utf-8") as stream:
        stream.write(line)


def device_node():
    for entry in Path("/sys/bus/usb/devices").glob("*"):
        try:
            if (entry / "idVendor").read_text().strip() != "2ca3":
                continue
            if (entry / "idProduct").read_text().strip() != "4015":
                continue
            bus = int((entry / "busnum").read_text())
            address = int((entry / "devnum").read_text())
            path = Path(f"/dev/bus/usb/{bus:03d}/{address:03d}")
            if path.is_char_device():
                return str(path)
        except (OSError, ValueError):
            continue
    return None


def box(*args):
    return subprocess.run(args, capture_output=True, text=True, timeout=40, check=False)


def inspect_worker():
    result = box("box-inspect", CONTAINER)
    if result.returncode:
        return None
    container = json.loads(result.stdout)[0]
    command = container["Config"]["Cmd"]
    if not isinstance(command, list) or command[:4] != ["/usr/bin/python3", "-B", WORKER, "--worker"]:
        raise RuntimeError(f"容器名称 {CONTAINER} 已被其他程序使用。")
    return container["State"]["Status"], command[-1]


def remove_worker(worker):
    if worker[0] in ("running", "restarting", "paused"):
        result = box("box-stop", CONTAINER)
        if result.returncode:
            raise RuntimeError(result.stderr.strip() or result.stdout.strip())
    result = box("box-rm", CONTAINER)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or result.stdout.strip())


def send_audio(recognizer, jobs):
    while True:
        frames = jobs.get()
        if frames is None:
            return
        data = array("h")
        for frame in frames:
            data.extend(round(max(-1.0, min(1.0, x)) * 32767) for x in frame)
        if sys.byteorder != "little":
            data.byteswap()
        buffer = io.BytesIO()
        with wave.open(buffer, "wb") as output:
            output.setparams((1, 2, RATE, 0, "NONE", "not compressed"))
            output.writeframes(data.tobytes())
        try:
            result = recognizer.transcribe(buffer.getvalue())
        except (OSError, ValueError, subprocess.TimeoutExpired) as error:
            log("speech_not_transcribed", audio_ms=len(frames) * 25, reason=str(error))
            continue
        log("transcript", text=result["raw_text"], audio_ms=result["audio_ms"],
            rms_dbfs=result["rms_dbfs"])


def capture(device):
    sys.path.insert(0, str(PROJECT / "app"))
    from audio.speech import SpeechRecognizer
    recognizer = SpeechRecognizer(PROJECT / "app/asr-models")
    jobs = Queue(maxsize=4)
    transcriber = Thread(target=send_audio, args=(recognizer, jobs), daemon=True)
    transcriber.start()
    pre_roll = deque(maxlen=16)
    segment = []
    consecutive_voice = silent = 0
    blocks = 0
    peak_power = 0.0
    next_heartbeat = monotonic() + 15
    frame_bytes = SAMPLES_PER_BLOCK * 4

    def enqueue():
        if len(segment) < 8:
            return
        try:
            jobs.put_nowait(list(segment))
        except Full:
            log("transcription_backlog", audio_ms=len(segment) * 25)

    try:
        with tempfile.TemporaryFile() as errors:
            with subprocess.Popen(
                [sys.executable, "-B", str(PROJECT / "app/audio/mic3_usb_capture.py"),
                 "--device", device, "--stream"],
                stdout=subprocess.PIPE, stderr=errors,
            ) as process:
                try:
                    while not STOP.is_set():
                        raw = process.stdout.read(frame_bytes)
                        if len(raw) != frame_bytes:
                            break
                        frame = array("f")
                        frame.frombytes(raw)
                        if sys.byteorder != "little":
                            frame.byteswap()
                        blocks += 1
                        power = sum(sample * sample for sample in frame) / len(frame)
                        peak_power = max(peak_power, power)
                        if blocks == 1:
                            log("audio_started", device=device, sample_rate=RATE)
                        if monotonic() >= next_heartbeat:
                            log("audio_received", device=device, audio_s=blocks / BLOCKS_PER_SECOND,
                                peak_rms_dbfs=round(10 * math.log10(peak_power), 1) if peak_power > 0 else None)
                            peak_power = 0.0
                            next_heartbeat = monotonic() + 15
                        voiced = power >= 0.0000631  # -42 dBFS
                        if not segment:
                            pre_roll.append(frame)
                            consecutive_voice = consecutive_voice + 1 if voiced else 0
                            if consecutive_voice >= 3:
                                segment.extend(pre_roll)
                                pre_roll.clear()
                        else:
                            segment.append(frame)
                            silent = 0 if voiced else silent + 1
                            if silent >= BLOCKS_PER_SECOND or len(segment) >= 25 * BLOCKS_PER_SECOND:
                                enqueue()
                                segment.clear()
                                consecutive_voice = silent = 0
                finally:
                    if process.poll() is None:
                        process.terminate()
                        try:
                            process.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            process.kill()
                if not STOP.is_set():
                    errors.seek(0)
                    reason = errors.read(2048).decode(errors="replace").strip()
                    log("audio_interrupted", device=device, reason=reason or "USB 音频流结束")
    finally:
        enqueue()
        try:
            jobs.put(None, timeout=2)
        except Full:
            pass
        transcriber.join(timeout=3)


def supervise():
    with (TEST_DIR / "listener.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return
        pid_path = TEST_DIR / "listener.pid"
        pid_path.write_text(f"{os.getpid()}\n", encoding="ascii")
        log("listener_started", pid=os.getpid())
        last_device = object()
        try:
            while not STOP.is_set():
                device = device_node()
                if device != last_device:
                    log("device_found" if device else "waiting_for_mic3", device=device)
                    last_device = device
                try:
                    worker = inspect_worker()
                    if worker and (worker[0] not in ("running", "restarting") or worker[1] != device):
                        remove_worker(worker)
                        worker = None
                    if device and not worker:
                        result = box("box-run", "--name", CONTAINER, "--gpu", "none",
                                     "--device", device, IMAGE, "--",
                                     "/usr/bin/python3", "-B", WORKER, "--worker", device)
                        if result.returncode:
                            log("worker_start_failed", device=device,
                                reason=result.stderr.strip() or result.stdout.strip())
                        else:
                            log("worker_started", device=device)
                except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as error:
                    log("worker_error", reason=str(error))
                STOP.wait(4)
        finally:
            try:
                worker = inspect_worker()
                if worker:
                    remove_worker(worker)
            finally:
                pid_path.unlink()
                log("listener_stopped")


def main():
    os.umask(0o077)
    TEST_DIR.mkdir(exist_ok=True)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worker", metavar="USB_NODE", help=argparse.SUPPRESS)
    args = parser.parse_args()
    signal.signal(signal.SIGINT, lambda *_: STOP.set())
    signal.signal(signal.SIGTERM, lambda *_: STOP.set())
    if args.worker:
        try:
            capture(args.worker)
        except Exception as error:
            log("capture_error", device=args.worker, reason=str(error))
            raise
    else:
        supervise()


if __name__ == "__main__":
    main()
