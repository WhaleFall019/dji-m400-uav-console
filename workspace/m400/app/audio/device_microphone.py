"""Stream PCM from the DJI Mic receiver attached to the Manifold."""

import os
import re
import subprocess
import sys
from pathlib import Path
from select import select
from threading import Lock
from uuid import uuid4
from time import monotonic_ns
from diagnostics.trace import event

from .mic3_usb_capture import RATE as USB_AUDIO_RATE


AUDIO_RATE = 16000
USB_CARD = re.compile(r"^\s*(\d+)\s+\[([\w ]+)\]\s*:\s*USB-Audio\s*-\s*(.+)$", re.M)
CAPTURE_PCM = re.compile(r"^(\d+)-(\d+):.*\bcapture\s+[1-9]", re.M)
DJI_INPUT = re.compile(r"dji\s+mic\s*3\b|wireless mic(?:rophone)? rx\b", re.I)


class DeviceMicrophone:
    def __init__(self, alsa=Path("/proc/asound"), usb=Path("/sys/bus/usb/devices"), sound=Path("/sys/class/sound")):
        self.alsa = alsa
        self.usb = usb
        self.sound = sound
        self.lock = Lock()
        self.usb_device = os.environ.get("M4E_MIC3_USB_DEVICE")

    @staticmethod
    def is_receiver(device):
        try:
            vendor = (device / "idVendor").read_text().strip()
            product = (device / "idProduct").read_text().strip()
        except OSError:
            return False
        return vendor == "2ca3" and product in ("4015", "4115")

    def input_device(self):
        try:
            cards = (self.alsa / "cards").read_text(errors="replace")
            pcms = (self.alsa / "pcm").read_text(errors="replace")
        except OSError:
            return None
        for card in USB_CARD.finditer(cards):
            if not DJI_INPUT.search(card[3]):
                continue
            device = (self.sound / f"card{card[1]}" / "device").resolve()
            if not any(self.is_receiver(parent) for parent in (device, *device.parents)):
                continue
            matches = (pcm for pcm in CAPTURE_PCM.finditer(pcms) if int(pcm[1]) == int(card[1]))
            pcm = next(matches, None)
            if pcm is not None:
                return f"plughw:CARD={card[2].strip()},DEV={int(pcm[2])}"
        return None

    def status(self):
        if self.raw_receiver():
            return "ready"
        if self.input_device():
            return "ready"
        if any(self.is_receiver(device) for device in self.usb.glob("*")):
            return "usb_only"
        return "missing"

    def raw_receiver(self):
        if not self.usb_device or not os.access(self.usb_device, os.R_OK | os.W_OK):
            return None
        device_path = Path(self.usb_device)
        for device in self.usb.glob("*"):
            if not self.is_receiver(device):
                continue
            try:
                bus = int((device / "busnum").read_text())
                address = int((device / "devnum").read_text())
            except (OSError, ValueError):
                continue
            if device_path == Path(f"/dev/bus/usb/{bus:03d}/{address:03d}"):
                return device_path
        return None

    def stream(self, handler):
        if not self.lock.acquire(blocking=False):
            handler.respond(409, {"error": "妙算上的 DJI Mic 3 正在录音。"})
            return
        process = None
        session=uuid4().hex
        try:
            raw_device = self.raw_receiver()
            alsa_device = self.input_device() if raw_device is None else None
            if raw_device:
                command = [
                    sys.executable, str(Path(__file__).with_name("mic3_usb_capture.py")),
                    "--device", str(raw_device), "--stream",
                ]
                rate, audio_format = USB_AUDIO_RATE, "f32le"
            elif alsa_device:
                command = [
                    "/usr/bin/arecord", "-q", "-D", alsa_device, "-t", "raw", "-f", "S16_LE", "-c", "1",
                    "-r", str(AUDIO_RATE), "--period-time=25000", "--buffer-time=100000",
                ]
                rate, audio_format = AUDIO_RATE, "s16le"
            else:
                error = ("已识别 DJI Mic 3，正在等待容器绑定。系统会自动重试。"
                         if self.status() == "usb_only" else "妙算未识别到 DJI Mic 3。")
                handler.respond(503, {"error": error})
                return
            try:
                process = subprocess.Popen(
                    command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                    env=dict(os.environ,UAV_AUDIO_SESSION=session,UAV_COMPONENT='audio_usb'),
                )
                fd = process.stdout.fileno()
                first = os.read(fd, 4096) if select([fd], [], [], 3)[0] else b""
            except OSError:
                first = b""
            if not first:
                handler.respond(503, {"error": "妙算无法打开 DJI Mic 3 的音频输入。"})
                return
            event('audio.capture_ready',trace_id=session,audio_session_id=session,
                  node=str(raw_device or alsa_device),sample_rate=rate,format=audio_format,
                  process_pid=process.pid,first_pcm_mono_ns=monotonic_ns())
            handler.close_connection = True
            handler.connection.settimeout(4)
            handler.send_response(200)
            handler.send_header("Content-Type", "application/octet-stream")
            handler.send_header("Cache-Control", "no-store")
            handler.send_header("X-Audio-Sample-Rate", str(rate))
            handler.send_header("X-Audio-Format", audio_format)
            handler.send_header('X-Audio-Session',session)
            handler.send_header("Connection", "close")
            handler.end_headers()
            handler.wfile.write(first)
            while select([fd], [], [], 3)[0]:
                audio = os.read(fd, 4096)
                if not audio:
                    break
                handler.wfile.write(audio)
        except OSError:
            # The browser closes the connection when recording ends.
            pass
        finally:
            event('audio.capture_closed',trace_id=session,audio_session_id=session)
            try:
                if process is not None:
                    process.terminate()
                    try:
                        process.wait(timeout=1)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
                    process.stdout.close()
            finally:
                self.lock.release()
