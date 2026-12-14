#!/usr/bin/env python3
"""Read a single model plan as JSON and call the corresponding ROS2 Trigger."""

import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import subprocess
from diagnostics.trace import span
import sys
from secrets import token_hex

from .psdk_client import BENCH, BENCH_START, BENCH_STOP, PROPS_ACTIONS, BridgeError


SERVICES = {action: f"/m4e/{action}" for action in ("takeoff", "land", BENCH, BENCH_START, BENCH_STOP)}


class RosPlanError(ValueError):
    """The plan is invalid or a ROS2 service did not return a response."""


def read_action(plan):
    if plan == {"action": BENCH, "duration_ms": 1000} and type(plan["duration_ms"]) is int:
        return BENCH
    if not isinstance(plan, dict) or set(plan) != {"action"}:
        raise RosPlanError("请输入单步起飞、降落或无桨计划。")
    action = plan["action"]
    if action not in ("takeoff", "land", BENCH_START, BENCH_STOP):
        raise RosPlanError("只接受起飞、降落和无桨动作。")
    return action


def unique_fields(pairs):
    fields = dict(pairs)
    if len(fields) != len(pairs):
        raise RosPlanError("JSON 计划含重复字段。")
    return fields


@contextmanager
def ros_node():
    os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
    try:
        import rclpy
        from std_srvs.srv import SetBool, Trigger
    except ImportError as error:
        raise RosPlanError("缺少 rclpy 或 std_srvs，请载入 ROS2 环境。") from error
    rclpy.init(args=[])
    node = None
    try:
        node = rclpy.create_node("m4e_json_client_" + token_hex(4))
        yield rclpy, node, Trigger, SetBool
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def call_action(action, props_removed=False):
    if action in PROPS_ACTIONS:
        raise RosPlanError("M400 无桨测试禁止启动电机。")
    service = SERVICES[action]
    with ros_node() as (ros, node, trigger, set_bool):
        interface = set_bool if action in PROPS_ACTIONS else trigger
        client = node.create_client(interface, service)
        if not client.wait_for_service(timeout_sec=1.5):
            raise RosPlanError(f"{service} 尚未就绪。")
        request = interface.Request()
        if action in PROPS_ACTIONS:
            request.data = True
        future = client.call_async(request)
        ros.spin_until_future_complete(node, future, timeout_sec=3.5)
        if not future.done() or future.exception() is not None:
            raise RosPlanError(f"未收到 {service} 的响应，指令状态待核对。")
        response = future.result()
        if response is None:
            raise RosPlanError(f"{service} 返回了空回执。")
    if response.success is True:
        return {"queued": True, "service": service}
    return {"queued": False, "service": service, "reason": response.message}


def check_services():
    with ros_node() as (_, node, trigger, set_bool):
        for action in ("takeoff", "land"):
            client = node.create_client(trigger, SERVICES[action])
            if not client.wait_for_service(timeout_sec=0.7):
                raise RosPlanError("起飞或降落的 ROS2 服务尚未就绪。")
        voice_stop = node.create_client(trigger, SERVICES[BENCH_STOP]).wait_for_service(timeout_sec=0.7)
    return {"ros2_ready": True, "bench_ros2_ready": False, "bench_voice_ros2_ready": voice_stop}


class Ros2PlanClient:
    """Web adapter. Aircraft commands go exclusively through the JSON CLI."""

    def __init__(self, telemetry, python=None):
        self.telemetry = telemetry
        self.python = python or os.environ.get("M4E_ROS2_PYTHON") or sys.executable
        self.app_dir = Path(__file__).resolve().parents[1]

    def _run(self, arguments, data=None):
        try:
            with span('ros.status.probe' if arguments == ['--status'] else 'ros.cli.command'):
                process = subprocess.run(
                    [self.python, "-m", "ros_bridge.json_to_ros2", *arguments],
                    cwd=self.app_dir, input=data, capture_output=True,
                    text=True, timeout=6, check=False,
                )
        except (OSError, subprocess.TimeoutExpired) as error:
            raise BridgeError("调用 ROS2 程序时未收到回执。") from error
        if process.returncode != 0:
            raise BridgeError(process.stderr.strip() or "ROS2 服务尚未就绪。")
        lines = process.stdout.splitlines()
        try:
            response = json.loads(lines[-1])
        except (IndexError, ValueError) as error:
            raise BridgeError("ROS2 程序返回了无效的回执。") from error
        if not isinstance(response, dict):
            raise BridgeError("ROS2 程序返回了无效的回执。")
        return response

    def status(self):
        state = self.telemetry.status()
        from .bridge_health import read_health
        from diagnostics.trace import event,current_id
        discovered=read_health(getattr(self.telemetry,'path',self.app_dir/'control-ipc/psdk.sock'))
        event('ros.status.cached',task_file=bool(current_id()),source=discovered['ros_status_source'],
              age_ms=discovered['ros_status_age_ms'],ready=discovered['ros2_ready'])
        return {
            **state,
            "ros_status_source":discovered["ros_status_source"],
            "ros_status_age_ms":discovered["ros_status_age_ms"],
            "ros2_ready": discovered.get("ros2_ready") is True,
            "bench_ros2_ready": discovered.get("bench_ros2_ready") is True,
            "bench_voice_ros2_ready": discovered.get("bench_voice_ros2_ready") is True,
        }

    def queue(self, action):
        plan = {"action": action}
        if action == BENCH:
            plan["duration_ms"] = 1000
        flags = ["--props-removed"] if action in PROPS_ACTIONS else []
        return self._run(flags, json.dumps(plan))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--status", action="store_true", help="只检查 ROS2 服务是否可达。")
    parser.add_argument("--props-removed", action="store_true", help="确认现场已拆除全部螺旋桨。")
    args = parser.parse_args()
    try:
        if args.status:
            result = check_services()
        else:
            action = read_action(json.load(sys.stdin, object_pairs_hook=unique_fields))
            result = call_action(action, args.props_removed)
    except (RosPlanError, json.JSONDecodeError, RuntimeError) as error:
        parser.exit(2, f"{error}\n")
    print(json.dumps(result, ensure_ascii=False))


if __name__ == "__main__":
    main()
