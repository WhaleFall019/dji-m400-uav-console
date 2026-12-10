from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock
from urllib.error import URLError
from urllib.request import Request, urlopen
import json
import os
import re
import sys
from time import perf_counter

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from audio.device_microphone import DeviceMicrophone
from audio.speech import SpeechRecognizer
from audio.voice_correction import correct_transcript
from console.m4e_control import ControlError, PlanControl
from planner.compact_plan import render_plan, request_plan
from ros_bridge.json_to_ros2 import Ros2PlanClient
from ros_bridge.psdk_client import LocalController


MODEL_URL = "http://127.0.0.1:18713"
MODEL_NAME = "qwen3-1.7b-v9"
MAX_AUDIO = 8 * 1024 * 1024
MAX_JSON = 8192
CONTROL_PAGE = Path(__file__).resolve().with_name("m4e.html").read_bytes()


def model_content(payload, timeout):
    request = Request(
        MODEL_URL + "/v1/chat/completions",
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
    )
    with urlopen(request, timeout=timeout) as response:
        return json.load(response)["choices"][0]["message"]["content"]


def complete(text):
    payload = {
        "model": MODEL_NAME,
        "messages": [{"role": "user", "content": text + "\n/no_think"}],
        "max_tokens": 48,
        "temperature": 0,
    }
    return model_content(payload, timeout=120)


def preview(text):
    started = perf_counter()
    corrected, corrections = correct_transcript(text)
    payload, branches = request_plan(corrected)
    payload.update(model=MODEL_NAME, stream=False)
    raw = model_content(payload, timeout=35)
    analysis, command = render_plan(raw, corrected, branches)
    return {
        "mode": "conditional_preview" if branches else "preview",
        "analysis": analysis,
        "command": command,
        "raw": raw,
        "corrected_text": corrected,
        "corrections": corrections,
        "seconds": round(perf_counter() - started, 3),
    }


class Handler(BaseHTTPRequestHandler):
    def respond(self, status, value, content_type="application/json; charset=utf-8"):
        body = value if isinstance(value, bytes) else json.dumps(value, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in {"/", "/m4e", "/m4e/"}:
            request_path = Path("/app/control-ipc/psdk-start.request")
            try:
                os.close(os.open(request_path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644))
            except FileExistsError:
                pass
            except OSError as error:
                self.log_error("Could not request PSDK recovery: %s", error)
            self.respond(200, CONTROL_PAGE, "text/html; charset=utf-8")
        elif self.path == "/api/m4e/status":
            status = self.server.m4e_control.status()
            status["mic_status"] = self.server.microphone.status()
            self.respond(200, status)
        elif self.path == "/health":
            try:
                with urlopen(MODEL_URL + "/health", timeout=2) as response:
                    model_ready = response.status == 200
            except (URLError, TimeoutError):
                model_ready = False
            self.respond(200 if model_ready else 503, {"asr": "ready", "model": "ready" if model_ready else "loading"})
        else:
            self.respond(404, {"error": "Unknown endpoint."})

    def do_POST(self):
        if self.path in {"/api/m4e/plan", "/api/m4e/execute", "/api/m4e/microphone", "/api/m4e/bench/stop"}:
            self.handle_m4e_control()
            return
        if self.path not in {"/transcribe", "/voice-chat", "/chat", "/api/transcribe", "/api/plan"}:
            self.respond(404, {"error": "Unknown endpoint."})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            is_text = self.path in {"/chat", "/api/plan"}
            limit = MAX_JSON if is_text else MAX_AUDIO
            if not 0 < length <= limit:
                raise ValueError("请输入较短的文字或录音。")
            body = self.rfile.read(length)
            if is_text:
                text = json.loads(body)["text"]
                if not isinstance(text, str) or not text.strip():
                    raise ValueError("请输入要分析的文字。")
                if self.path == "/api/plan":
                    text = text.strip()
                    if len(text) > 500 or "\r" in text or "\n" in text:
                        raise ValueError("请输入 1～500 字的单行指令。")
                    self.respond(200, preview(text))
                else:
                    self.respond(200, {"reply": complete(text)})
                return
            with self.server.asr_lock:
                result = self.server.recognizer.transcribe(body)
            if self.path == "/voice-chat":
                result["reply"] = complete(result["corrected_text"])
            self.respond(200, result)
        except (ValueError, KeyError, TypeError) as error:
            self.respond(400, {"error": str(error)})
        except (URLError, TimeoutError, OSError) as error:
            self.respond(503, {"error": str(error)})

    def handle_m4e_control(self):
        host = self.headers.get("Host", "")
        origin = self.headers.get("Origin", "")
        if not re.fullmatch(r"(?:127\.0\.0\.1|localhost)(?::[1-9][0-9]{0,4})?", host) or origin != f"http://{host}":
            self.respond(403, {"error": "请从妙算控制页发起请求。"})
            return
        if self.path == "/api/m4e/microphone":
            self.server.microphone.stream(self)
            return
        if self.path == "/api/m4e/bench/stop":
            self.respond(202, self.server.m4e_control.force_stop())
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if self.headers.get_content_type() != "application/json" or not 0 < length <= MAX_JSON:
                raise ValueError
            request = json.loads(self.rfile.read(length))
            if not isinstance(request, dict):
                raise ValueError
            if self.path == "/api/m4e/plan":
                mode = request.get("mode", "flight")
                text = request.get("transcript" if mode in ("bench", "bench_voice", "bench_stop") else "text")
                result = self.server.m4e_control.plan(text, mode)
            else:
                result = self.server.m4e_control.execute(request)
            self.respond(200, result)
        except ControlError as error:
            body = {"error": str(error)}
            if error.code:
                body["code"] = error.code
            if error.model_plan is not None:
                body["model_plan"] = error.model_plan
            self.respond(error.status, body)
        except ValueError:
            self.respond(400, {"error": "请求必须是 JSON 对象。"})
        except (URLError, TimeoutError, OSError, KeyError, IndexError):
            self.respond(502, {"error": "本机模型暂时无法生成计划。"})


if __name__ == "__main__":
    server = ThreadingHTTPServer(("127.0.0.1", 18092), Handler)
    server.microphone = DeviceMicrophone()
    telemetry = LocalController("/app/control-ipc/psdk.sock")
    server.m4e_control = PlanControl(
        model_content, Ros2PlanClient(telemetry, python="/app/deployment/ros2-python"), MODEL_NAME,
    )
    server.recognizer = SpeechRecognizer(Path("/app/asr-models"))
    server.asr_lock = Lock()
    print("Paraformer INT8 ready on 127.0.0.1:18092", flush=True)
    server.serve_forever()
