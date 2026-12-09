"""Preserve typed parameters across explicit confirmation and ROS 2 dispatch."""
from pathlib import Path
from secrets import token_urlsafe
from threading import Lock
from time import monotonic
import json
import os
import subprocess

from planner.command_params import MOTION_STATES, valid_params
from planner.compact_plan import ACTION_LABELS
from ros_bridge.motion_client import MotionError, SERVERS


class MotionPlans:
    def __init__(self, status, python):
        self.status = status
        self.python = python
        self.app = Path(__file__).resolve().parents[1]
        self.lock = Lock()
        self.dispatch = Lock()
        self.pending = {}

    def run_client(self, step, probe=False):
        args = [self.python, "-m", "ros_bridge.motion_client"]
        if probe:
            args.append("--probe")
        environment = os.environ.copy()
        if step["action"] == "takeoff":
            overlay = self.app.parent / "ros2_stage1" / "install"
            for key, path in (
                ("AMENT_PREFIX_PATH", overlay),
                ("PYTHONPATH", overlay / "local/lib/python3.10/dist-packages"),
                ("LD_LIBRARY_PATH", overlay / "lib"),
            ):
                environment[key] = os.pathsep.join(part for part in (str(path), environment.get(key, "")) if part)
        try:
            result = subprocess.run(args, input=json.dumps(step), text=True, capture_output=True,
                                    cwd=self.app, env=environment, timeout=5 if probe else 62, check=False)
        except (OSError, subprocess.TimeoutExpired) as error:
            raise MotionError("ROS 2 动作端未返回回执。") from error
        if result.returncode:
            raise MotionError(result.stderr.strip() or "ROS 2 动作端拒绝请求。")
        try:
            response = json.loads(result.stdout)
        except ValueError as error:
            raise MotionError("ROS 2 动作端回执格式无效。") from error
        if not isinstance(response, dict) or response.get("server") != SERVERS[step["action"]]:
            raise MotionError("ROS 2 动作端回执与请求不一致。")
        if probe and response.get("available") is not True:
            raise MotionError("ROS 2 动作端尚未就绪。")
        if not probe and (response.get("action") != step["action"] or response.get("params") != step["params"]):
            raise MotionError("ROS 2 动作端返回的参数与确认值不一致。")
        return response

    def prepare(self, plan):
        steps = (plan or {}).get("steps", [])
        if len(steps) != 1:
            return None
        step = steps[0]
        action = step.get("action")
        if action not in MOTION_STATES or "params" not in step:
            return None
        if step.keys() != {"action", "params"} or not valid_params(action, step["params"]):
            raise MotionError("当前控制接口只接受动作对应的数值参数，额外目标需要先核对。")
        self.run_client(step, probe=True)
        key = token_urlsafe(18)
        now = monotonic()
        stored = {"action": action, "params": dict(step["params"])}
        with self.lock:
            self.pending = {id_: entry for id_, entry in self.pending.items() if entry[1] > now}
            if len(self.pending) >= 32:
                self.pending.pop(next(iter(self.pending)))
            self.pending[key] = (stored, now + 90)
        return {"plan_id": key, "plan": step, "label": ACTION_LABELS[action], "motion": True}

    def execute(self, request):
        key = request.get("plan_id")
        if request.get("confirmed") is not True or request.get("mode") != "flight" or not isinstance(key, str):
            raise MotionError("请在飞行模式确认显示的动作及参数。")
        with self.lock:
            candidate = self.pending.pop(key, None)
        if candidate is None or candidate[1] <= monotonic():
            raise MotionError("计划已使用或过期，请重新生成。")
        step = candidate[0]
        if not self.dispatch.acquire(blocking=False):
            raise MotionError("已有参数化动作正在执行。")
        try:
            state = self.status()
            bench = state.get("bench_queue", {})
            if not state.get("ready") or state.get("flight_state") != MOTION_STATES[step["action"]]:
                raise MotionError("当前飞控状态不允许这项动作。")
            if bench.get("current", True) is not None or bench.get("pending") != []:
                raise MotionError("无桨动作正在执行或等待，请先结束无桨测试。")
            return self.run_client(step)
        finally:
            self.dispatch.release()
