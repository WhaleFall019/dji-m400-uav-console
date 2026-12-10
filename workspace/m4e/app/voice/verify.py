"""Voice interface for the installed NX model router."""

import argparse
import asyncio
import json
import os
from html import escape
import re
import subprocess
import sys
import time
from array import array
from pathlib import Path
from urllib.error import URLError
from urllib.request import Request, urlopen
from uuid import uuid4

from aiohttp import web

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "planner"))
from compact_plan import BRANCH, request_plan, render_plan
from compat_router import WORKSPACE, vehicle_binding
from agent_compact import Clarification, check_vehicle
from voice_correction import correct_transcript

APP = Path(__file__).resolve().parent
CODECS = APP.parent / "asr-runtime"
ASR_MODELS = APP.parent / "asr-models"
TARGETS = Path("/home/amov/UAV_AI/agent_deploy/.emergeagent/agents/emerge_planner/workspace/uav/fixed_targets.json")
ROUTER = os.getenv("NX_VERIFY_ROUTER_URL", "http://127.0.0.1:18714/v1/chat/completions")
MODEL = os.getenv("NX_VERIFY_MODEL_URL", "http://127.0.0.1:18713/v1/chat/completions")
SAMPLE_RATE = 16000
MAX_AUDIO = 8 * 1024 * 1024
MAX_TEXT = 8192
LABELS = {"N": "前往", "P": "拍照", "R": "返航", "T": "起飞", "L": "降落"}


class SpeechRecognizer:
    def __init__(self, model_dir):
        sys.path.insert(0, str(CODECS / "python"))
        import sherpa_onnx

        self.recognizer = sherpa_onnx.OfflineRecognizer.from_paraformer(
            paraformer=str(model_dir / "model.int8.onnx"),
            tokens=str(model_dir / "tokens.txt"),
            num_threads=4, sample_rate=SAMPLE_RATE, provider="cpu",
        )

    def transcribe(self, audio):
        began = time.perf_counter()
        decoded = subprocess.run([
            str(CODECS / "bin/ffmpeg"), "-v", "error", "-nostdin", "-protocol_whitelist", "pipe",
            "-i", "pipe:0", "-map", "0:a:0", "-t", "30",
            "-ac", "1", "-ar", str(SAMPLE_RATE), "-f", "s16le", "pipe:1",
        ], input=audio, capture_output=True, timeout=12)
        if decoded.returncode or not decoded.stdout:
            raise ValueError("音频无法解码，请重新录音或选择常用格式的音频。")
        pcm = array("h")
        pcm.frombytes(decoded.stdout)
        stream = self.recognizer.create_stream()
        stream.accept_waveform(SAMPLE_RATE, [value / 32768.0 for value in pcm])
        self.recognizer.decode_stream(stream)
        transcript = stream.result.text.strip()
        if not transcript:
            raise ValueError("没有识别到文字，请靠近麦克风再说一次。")
        corrected, corrections = correct_transcript(transcript)
        return {"text": transcript, "corrected_text": corrected, "corrections": corrections,
                "seconds": round(time.perf_counter() - began, 3)}


def restore_arrival_pause(text, targets):
    aliases = set()
    for target in targets:
        if target.get("enabled") is False or target["id"] == "home":
            continue
        aliases.update(alias for alias in (target["id"], target.get("name"), *(target.get("class") or []))
                       if isinstance(alias, str) and alias)
    patterns = []
    for alias in sorted(aliases, key=lambda value: (-len(value), value)):
        pattern = re.escape(alias)
        if alias.isascii():
            pattern = r"(?<![a-z0-9_])" + pattern
        patterns.append(pattern)
    if not patterns:
        return text, []
    pause = re.compile(f"({'|'.join(patterns)})[ \t]*(到(?:点|达)(?:之)?后)", re.I)
    edits = []

    def replace(match):
        result = match[1] + "，" + match[2]
        edits.append({"from": match[0], "to": result})
        return result

    return pause.sub(replace, text), edits


def describe_steps(steps, targets):
    names = {target["id"]: target.get("name") for target in targets}
    commands = []
    for step in steps:
        label = step["instruction"]
        for call in step["tool_calls"]:
            if call["name"] == "uav_move_to__uav_move_to_target":
                identity = call["arguments"]["id"]
                label = f"前往{names.get(identity) or identity}（{identity}）"
        commands.append(label)
    return " → ".join(commands)


def preview_branches(text):
    payload, branches = request_plan(text)
    payload.update(model="default", stream=False)
    request = Request(MODEL, json.dumps(payload).encode(), {"Content-Type": "application/json"})
    with urlopen(request, timeout=35) as response:
        choice, = json.load(response)["choices"]
    raw = choice["message"]["content"]
    analysis, command = render_plan(raw, text, branches)
    return {
        "mode": "conditional_preview", "release": "nx3-compact-conditional-preview",
        "analysis": analysis, "command": command, "raw": raw, "plan": None,
    }


def route_plan(text, vehicle, resolver):
    started = time.monotonic()
    targets = json.loads(TARGETS.read_text())["targets"]
    corrected, corrections = correct_transcript(text)
    corrected, punctuation = restore_arrival_pause(corrected, targets)
    corrections.extend(punctuation)
    if BRANCH.search(corrected):
        try:
            check_vehicle(corrected, vehicle, resolver)
        except Clarification:
            result = formal_plan(corrected, targets)
        else:
            result = preview_branches(corrected)
    else:
        result = formal_plan(corrected, targets)
    return {
        **result, "corrected_text": corrected, "corrections": corrections,
        "seconds": round(time.monotonic() - started, 3),
    }


def formal_plan(text, targets):
    request_id = "web_verify_" + uuid4().hex[:16]
    body = {
        "model": "default", "stream": False,
        "messages": [{"role": "user",
                      "content": f"[request_id={request_id}] 用户原始指令：{text}\n执行模式：dry-run"}],
    }
    request = Request(ROUTER, json.dumps(body).encode(), {"Content-Type": "application/json"})
    with urlopen(request, timeout=35) as response:
        result = json.load(response)
        release = response.headers["X-NX-Compatible-Release"]
    template = result.get("planner_template", {})
    plan = json.loads(result["choices"][0]["message"]["content"])
    if plan.get("steps"):
        analysis = "Qwen 已选出动作及顺序，正式规划路由已核对并展开工具计划。"
        filtered = template.get("rejected_model_actions", [])
        if filtered:
            analysis += " 核对时移除了" + "、".join(LABELS.get(label, label) for label in filtered) + "。"
        command = describe_steps(plan["steps"], targets)
    else:
        analysis = "正式规划路由需要进一步核对。"
        command = plan["final_report"]
    return {
        "mode": "formal_plan", "release": release, "analysis": analysis, "command": command,
        "raw": template.get("raw_model_output"), "plan": plan,
    }


@web.middleware
async def loopback_only(request, handler):
    host = f"127.0.0.1:{request.app['port']}"
    if request.host != host or request.headers.get("Origin") not in (None, "http://" + host):
        raise web.HTTPForbidden()
    return await handler(request)


async def index(request):
    return web.Response(
        text=request.app["index_html"], content_type="text/html",
        headers={"Cache-Control": "no-store"},
    )


async def transcribe(request):
    try:
        audio = await request.read()
    except web.HTTPRequestEntityTooLarge:
        return web.json_response({"error": "录音文件超过 8 MB，请换一段较短的录音。"}, status=413)
    if not audio:
        return web.json_response({"error": "请录音或选择录音文件。"}, status=400)
    try:
        async with request.app["asr_lock"]:
            result = await asyncio.get_running_loop().run_in_executor(None, request.app["asr"].transcribe, audio)
    except ValueError as error:
        return web.json_response({"error": str(error)}, status=400)
    except (OSError, subprocess.SubprocessError, RuntimeError):
        return web.json_response({"error": "NX 语音转写失败，请重试。"}, status=502)
    return web.json_response(result)


async def plan(request):
    if request.content_length is None or request.content_length > MAX_TEXT:
        return web.json_response({"error": "请输入 1～500 字的单行指令。"}, status=400)
    try:
        text = (await request.json())["text"].strip()
        if not 0 < len(text) <= 500 or "\r" in text or "\n" in text:
            raise ValueError
    except (ValueError, TypeError, AttributeError, KeyError):
        return web.json_response({"error": "请输入 1～500 字的单行指令。"}, status=400)
    try:
        result = await asyncio.get_running_loop().run_in_executor(
            None, route_plan, text, request.app["vehicle_id"], request.app["vehicle_resolver"],
        )
    except (URLError, OSError, KeyError, ValueError, TypeError):
        return web.json_response({"error": "NX 模型路由暂不可用。"}, status=502)
    return web.json_response(result)


async def init_audio_lock(app):
    app["asr_lock"] = asyncio.Lock()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=18092)
    args = parser.parse_args()
    app = web.Application(client_max_size=MAX_AUDIO, middlewares=[loopback_only])
    app["port"] = args.port
    vehicle, app["vehicle_resolver"] = vehicle_binding(WORKSPACE)
    app["vehicle_id"] = vehicle["vehicle_id"]
    vehicle_name = vehicle["display_name"]
    targets = json.loads(TARGETS.read_text())["targets"]
    target = next((item["name"] for item in targets if item["id"] == "target_a" and item.get("enabled", True)), "A 点")
    app["index_html"] = (APP / "index.html").read_text().replace(
        "__VEHICLE__", escape(vehicle_name)).replace("__TARGET_A__", escape(target))
    app["asr"] = SpeechRecognizer(ASR_MODELS)
    app.on_startup.append(init_audio_lock)
    app.router.add_get("/", index)
    app.router.add_post("/api/transcribe", transcribe)
    app.router.add_post("/api/plan", plan)
    web.run_app(app, host="127.0.0.1", port=args.port)


if __name__ == "__main__":
    main()
