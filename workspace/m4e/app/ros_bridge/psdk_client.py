"""Local client for the Manifold PSDK controller."""

import json
import os
import socket


BENCH = "bench_motor_pulse"
BENCH_START = "bench_motor_start"
BENCH_STOP = "bench_motor_stop"
PROPS_ACTIONS = (BENCH, BENCH_START)
FLIGHT_ACTIONS = (
    "takeoff", "land", "return_home", "cancel_return_home", "cancel_landing", "confirm_landing",
)
SDK_IMMEDIATE = ("cancel_return_home", "cancel_landing", "confirm_landing", "force_landing")
COMMANDS = {
    "takeoff": b"TAKEOFF\n",
    "land": b"LANDING\n",
    "return_home": b"GO_HOME\n",
    "cancel_return_home": b"CANCEL_HOME\n",
    "cancel_landing": b"CANCEL_LAND\n",
    "confirm_landing": b"CONFIRM_LAND\n",
    "force_landing": b"FORCE_LAND\n",
    BENCH: b"BENCH_PULSE\n",
    BENCH_START: b"BENCH_START\n",
    BENCH_STOP: b"BENCH_STOP\n",
}
MAX_REPLY = 512


class BridgeError(Exception):
    """The local controller is unavailable or returned an invalid response."""


class LocalController:
    def __init__(self, path):
        self.path = os.fspath(path)

    def status(self):
        return self._request(b"STATUS\n")

    def vehicle_state(self):
        return self._request(b"VEHICLE_STATE\n", timeout=0.5)

    def queue(self, action):
        return self._request(COMMANDS[action])

    def start_motion(self, goal_id, kind, values):
        args = " ".join(format(value, ".15g") for value in values)
        return self._request(f"MOTION {goal_id} {kind} {args}\n".encode("ascii"), timeout=0.5)

    def motion_status(self, goal_id):
        return self._request(f"MOTION_STATUS {goal_id}\n".encode("ascii"), timeout=0.5)

    def cancel_motion(self, goal_id):
        return self._request(f"MOTION_CANCEL {goal_id}\n".encode("ascii"), timeout=0.5)

    def _request(self, command, timeout=2):
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
                client.settimeout(timeout)
                client.connect(self.path)
                client.sendall(command)
                with client.makefile("rb") as stream:
                    line = stream.readline(MAX_REPLY + 1)
        except OSError as error:
            raise BridgeError(f"本机 PSDK 桥接无应答，指令状态待核对。{error}") from error
        if len(line) > MAX_REPLY or not line.endswith(b"\n"):
            raise BridgeError("本机 PSDK 桥接返回了不完整的回执。")
        try:
            reply = json.loads(line)
        except (UnicodeDecodeError, ValueError) as error:
            raise BridgeError("本机 PSDK 桥接回执格式无效。") from error
        if not isinstance(reply, dict):
            raise BridgeError("本机 PSDK 桥接回执格式无效。")
        return reply
