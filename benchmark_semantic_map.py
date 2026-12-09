#!/usr/bin/env python3
"""Benchmark audio to a navigation plan using the backed-up semantic map."""

import argparse
from array import array
from contextlib import contextmanager
import json
import os
from pathlib import Path
import socket
from statistics import median
import subprocess
import sys
import tarfile
from tempfile import TemporaryDirectory
from time import perf_counter, sleep
from urllib.error import URLError
from urllib.request import Request, urlopen


COMMAND = "导航到椅子"
MAP_SKILL = "uav_semantic_map"
MOVE_SKILL = "uav_move_to"
MOVE_TOOL = "uav_move_to__uav_move_to_target"
BACKUP_WORKSPACE = "home/amov/UAV_AI/agent_deploy/.emergeagent/agents/emerge_planner/workspace"
SKILL_DOCS = {skill: f"skills/{skill}/SKILL.md" for skill in (MAP_SKILL, MOVE_SKILL)}
MAP_SCRIPT = f"skills/{MAP_SKILL}/scripts/{MAP_SKILL}.py"
FIXED_TARGETS = "uav/fixed_targets.json"


def args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--asr-model-dir", type=Path, required=True)
    parser.add_argument("--planner-backup", type=Path, required=True)
    parser.add_argument("--audio", type=Path, help="Use a recording instead of synthesizing the default command.")
    parser.add_argument("--runs", type=int, default=5)
    options = parser.parse_args()
    if options.runs < 1:
        parser.error("--runs must be positive")
    return options


def restore_map(backup, workspace):
    with tarfile.open(backup, "r:gz") as archive:
        for name in (*SKILL_DOCS.values(), MAP_SCRIPT, FIXED_TARGETS):
            destination = workspace / name
            destination.parent.mkdir(parents=True, exist_ok=True)
            with archive.extractfile(f"{BACKUP_WORKSPACE}/{name}") as source:
                destination.write_bytes(source.read())


@contextmanager
def llama_server(model, scratch):
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    url = f"http://127.0.0.1:{port}"
    log = scratch / "llama.log"
    with log.open("w", encoding="utf-8") as logfile, subprocess.Popen(
        [
            "llama-server", "-m", str(model), "--host", "127.0.0.1", "--port", str(port),
            "-c", "2048", "-ngl", "99", "--parallel", "1", "--reasoning", "off", "-t", "4",
        ],
        stdout=logfile,
        stderr=subprocess.STDOUT,
    ) as server:
        try:
            deadline = perf_counter() + 60
            while perf_counter() < deadline and server.poll() is None:
                try:
                    with urlopen(url + "/health", timeout=1):
                        break
                except (URLError, TimeoutError):
                    sleep(0.1)
            else:
                raise RuntimeError(f"llama-server failed to start:\n{log.read_text()[-4000:]}")
            yield url
        finally:
            if server.poll() is None:
                server.terminate()
                try:
                    server.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    server.kill()


def object_schema(properties):
    return {
        "type": "object",
        "properties": properties,
        "required": list(properties),
        "additionalProperties": False,
    }


def complete(url, system, user, properties, max_tokens=80):
    payload = {
        "messages": [{"role": "system", "content": system}, {"role": "user", "content": user}],
        "temperature": 0,
        "max_tokens": max_tokens,
        "stream": False,
        "response_format": {
            "type": "json_object",
            "schema": object_schema(properties),
        },
    }
    request = Request(
        url + "/v1/chat/completions",
        data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
        headers={"Content-Type": "application/json"},
    )
    with urlopen(request, timeout=30) as response:
        completion = json.load(response)
    return json.loads(completion["choices"][0]["message"]["content"])


def normalize_target(text):
    return "".join(text.split()).casefold()


def query_map(workspace, option, value):
    result = subprocess.run(
        [sys.executable, str(workspace / MAP_SCRIPT), option, value],
        env={**os.environ, "UAV_FIXED_TARGETS": str(workspace / FIXED_TARGETS)},
        capture_output=True, text=True, check=True, timeout=10,
    )
    data = json.loads(result.stdout)
    if data["status"] != "SUCCESS":
        raise ValueError(f"Map query failed for {value!r}")
    return data


def run(url, recognizer, audio, workspace):
    times = {}

    def record(name, started):
        times[name] = perf_counter() - started

    audio_start = perf_counter()
    pcm = subprocess.run(
        ["ffmpeg", "-v", "error", "-nostdin", "-i", str(audio), "-ac", "1",
         "-ar", "16000", "-f", "f32le", "pipe:1"],
        check=True, capture_output=True, timeout=15,
    ).stdout
    record("audio_conversion", audio_start)
    samples = array("f")
    samples.frombytes(pcm)
    stream = recognizer.create_stream()
    stream.accept_waveform(16000, list(samples))
    started = perf_counter()
    recognizer.decode_stream(stream)
    transcript = stream.result.text.strip()
    record("paraformer_decode", started)
    record("asr_total", audio_start)
    if not transcript:
        raise ValueError("Paraformer returned an empty transcript")

    planning_start = perf_counter()
    selection = complete(
        url,
        "判断用户是否要导航到指定物体或地点。导航意图选择 uav_move_to，其他请求选择 none。"
        "只输出 JSON。",
        transcript,
        {"skill": {"enum": [MOVE_SKILL, "none"]}},
    )
    if selection["skill"] != MOVE_SKILL:
        raise ValueError(f"No target navigation skill selected for transcript: {transcript}")
    record("receive_to_llm1_plan", planning_start)

    started = perf_counter()
    move_doc = (workspace / SKILL_DOCS[MOVE_SKILL]).read_text(encoding="utf-8")
    record("read_move_to_skill", started)

    started = perf_counter()
    move_instructions = move_doc.split("## Planner 输出规范", 1)[0]
    query = complete(
        url,
        "当前任务是导航到用户指定的目标，需先按地点名称查询地图。"
        "选用 uav_semantic_map，从用户指令原样摘出目的地名称填入 target。只输出 JSON。"
        f"\n导航技能说明：{move_instructions}",
        transcript,
        {"skill": {"enum": [MAP_SKILL]}, "target": {"type": "string"}},
    )
    identifier = query["target"].strip()
    normalized = normalize_target(identifier)
    if query["skill"] != MAP_SKILL or not normalized or normalized not in normalize_target(transcript):
        raise ValueError(f"The model's target {identifier!r} was absent from the transcript")
    record("llm2_plan_name_query", started)

    started = perf_counter()
    map_doc = (workspace / SKILL_DOCS[query["skill"]]).read_text(encoding="utf-8")
    record("read_semantic_map_skill", started)

    started = perf_counter()
    targets = query_map(workspace, "--id", identifier)
    if len(targets["results"]) != 1:
        raise ValueError(f"Expected one map result for {identifier!r}")
    target = targets["results"][0]
    aliases = (target["id"], target["name"], *target.get("class", []))
    if normalized not in {normalize_target(value) for value in aliases}:
        raise ValueError(f"The map returned only a partial match for {identifier!r}")
    record("semantic_query1_name", started)

    started = perf_counter()
    classes = target["class"]
    if not classes:
        raise ValueError(f"The map did not provide a class for {identifier!r}")
    class_query = complete(
        url,
        "按备份语义地图的 --class 参数再核对刚找到的导航目标。"
        "从已登记类别中选择与用户目的地最贴近、最具体的一项。"
        "有与目的地同名的类别时优先选这一项。只输出 JSON。"
        f"\n地图技能说明：{map_doc.split('## Planner 输出规范', 1)[0]}",
        json.dumps({
            "destination": identifier,
            "map_target": target["name"],
            "registered_classes": classes,
        }, ensure_ascii=False),
        {"class": {"enum": classes}},
    )
    object_class = class_query["class"]
    if object_class not in classes:
        raise ValueError(f"The model selected an unregistered map class: {object_class!r}")
    record("llm3_plan_class_query", started)

    started = perf_counter()
    class_results = query_map(workspace, "--class", object_class)
    matches = [item for item in class_results["results"] if item["id"] == target["id"]]
    if matches != [target] or class_results["frame_id"] != targets["frame_id"]:
        raise ValueError(f"The class query did not confirm the map target {identifier!r}")
    record("semantic_query2_class", started)

    started = perf_counter()
    tool_call = {"name": MOVE_TOOL, "arguments": {"id": target["id"]}}
    plan_step = object_schema({
        "id": {"enum": [1]},
        "instruction": {"type": "string"},
        "parallel_group": {"type": "null"},
        "tool_calls": {
            "type": "array", "minItems": 1, "maxItems": 1,
            "items": object_schema({
                "name": {"enum": [MOVE_TOOL]},
                "arguments": object_schema({"id": {"enum": [target["id"]]}}),
            }),
        },
        "tool_execution_mode": {"enum": ["sequential"]},
    })
    plan = complete(
        url,
        "根据已读导航技能和已查到的目标生成一个导航计划。"
        f"用地图记录的规范目标 ID，instruction 写明目的地「{target['name']}」。只输出计划 JSON。",
        json.dumps({
            "transcript": transcript,
            "skill_doc": move_doc.split("## 结构化示例", 1)[0],
            "map_target": {"id": target["id"], "name": target["name"]},
        }, ensure_ascii=False),
        {
            "response_mode": {"enum": [2]},
            "steps": {"type": "array", "minItems": 1, "maxItems": 1, "items": plan_step},
        },
        max_tokens=160,
    )
    if (plan["response_mode"] != 2 or len(plan["steps"]) != 1
            or plan["steps"][0]["tool_calls"] != [tool_call]
            or not plan["steps"][0]["instruction"].strip()):
        raise ValueError(f"The model did not return a valid navigation plan: {plan!r}")
    record("llm4_generate_navigation_plan", started)
    record("text_to_plan", planning_start)
    record("audio_to_plan", audio_start)
    return {
        "transcript": transcript,
        "skills_read": [MOVE_SKILL, MAP_SKILL],
        "tool_query": identifier,
        "class_query": object_class,
        "map_mode": targets["mode"],
        "target": target,
        "plan": plan,
        "route_status": "not_checked",
        "seconds": times,
    }


def main():
    options = args()
    import sherpa_onnx

    with TemporaryDirectory(prefix="semantic-map-bench-") as directory:
        scratch = Path(directory)
        restore_map(options.planner_backup, scratch)
        audio = options.audio
        if audio is None:
            audio = scratch / "command.aiff"
            subprocess.run(["say", "-v", "Tingting", "-o", str(audio), COMMAND], check=True)
        recognizer = sherpa_onnx.OfflineRecognizer.from_paraformer(
            paraformer=str(options.asr_model_dir / "model.int8.onnx"),
            tokens=str(options.asr_model_dir / "tokens.txt"),
            num_threads=4, sample_rate=16000, provider="cpu",
        )
        with llama_server(options.model, scratch) as url:
            run(url, recognizer, audio, scratch)
            rows = [run(url, recognizer, audio, scratch) for _ in range(options.runs)]
        response = {
            "command": COMMAND if options.audio is None else None,
            "runs": len(rows),
            "median_seconds": {
                stage: median(row["seconds"][stage] for row in rows)
                for stage in rows[0]["seconds"]
            },
            "results": rows,
        }
        print(json.dumps(response, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
