"""Serialize ground motor actions independently of the recording session."""

from collections import deque
from threading import Condition, Thread
from time import monotonic

from ros_bridge.psdk_client import BENCH, BENCH_START, BENCH_STOP, BridgeError


BENCH_LABELS = {
    BENCH: "地面电机运行 1 秒后停止",
    BENCH_START: "启动地面电机",
    BENCH_STOP: "停止地面电机",
}
ACTIVE = {"queued", "starting", "timing", "running", "stopping"}
STOP_CONFIRMED = {"idle", "stopped_confirmed", "timeout_stopped", "cancelled"}
STOP_UNCERTAIN = {"motor_stop_unconfirmed", "unexpected_airborne"}
MAX_QUEUED = 8


class BenchQueue:
    def __init__(self, controller):
        self.controller = controller
        self.condition = Condition()
        self.pending = deque()
        self.current = None
        self.urgent_stop = False
        self.last = None
        self.deadline = 0
        Thread(target=self._work, name="bench-actions", daemon=True).start()

    def snapshot(self):
        with self.condition:
            waiting = [self._item(action) for action in self.pending]
            if self.urgent_stop:
                waiting.insert(0, self._item(BENCH_STOP, forced=True))
            return {"current": self.current, "pending": waiting, "last": self.last}

    def enqueue(self, action):
        with self.condition:
            if action == BENCH_STOP and self.current is not None:
                if self.current["action"] != BENCH_STOP and (not self.pending or self.pending[0] != BENCH_STOP):
                    self.pending.appendleft(action)
            elif len(self.pending) < MAX_QUEUED:
                self.pending.append(action)
            else:
                return False
            self.condition.notify()
            return True

    def force_stop(self):
        with self.condition:
            self.pending.clear()
            self.urgent_stop = True
            self.condition.notify()

    @staticmethod
    def _item(action, forced=False):
        return {"action": action, "label": "强制关闭电机" if forced else BENCH_LABELS[action]}

    def _work(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.current or self.pending or self.urgent_stop)
                if self.urgent_stop:
                    self.urgent_stop = False
                    task = self._item(BENCH_STOP, forced=True)
                elif self.pending and (self.current is None or self.pending[0] == BENCH_STOP):
                    task = self._item(self.pending.popleft())
                else:
                    task = None
                if task:
                    self.current = task

            if task:
                self._dispatch(task["action"])
            else:
                self._observe()
                with self.condition:
                    if self.current and not self.urgent_stop:
                        self.condition.wait(timeout=0.15)

    def _read_state(self):
        try:
            status = self.controller.telemetry.status()
        except BridgeError:
            return {}
        if status.get("sdk_ready") is True and status.get("telemetry_ready") is True:
            return status
        return {}

    def _dispatch(self, action):
        state = self._read_state()
        flight = state.get("flight_state")
        if action != BENCH_STOP:
            with self.condition:
                if self.urgent_stop:
                    return
        if flight == "air" or (action != BENCH_STOP and
                               (flight != "ground" or state.get("bench_state") in ACTIVE)):
            self._finish("地面状态检查未通过，已清空待执行动作。", clear=True)
            return
        if action == BENCH_STOP and flight == "ground" and state.get("bench_state") not in ACTIVE:
            self._finish("飞控确认电机已停止。")
            return
        try:
            reply = self.controller.queue(action)
        except BridgeError:
            self._finish("动作回执缺失，已清空队列，请查看飞控状态。", clear=True)
            return
        if reply.get("queued") is not True:
            reason = reply.get("reason", "unknown")
            self._finish(f"控制器拒绝动作（{reason}）。", clear=True)
            return
        self.deadline = monotonic() + 15

    def _observe(self):
        state = self._read_state()
        bench = state.get("bench_state")
        ground = state.get("flight_state") == "ground"
        if ground and bench in STOP_CONFIRMED:
            self._finish("飞控确认电机已停止。")
        elif bench in STOP_UNCERTAIN or state.get("flight_state") == "air" or monotonic() >= self.deadline:
            self._finish("无法确认安全停机，已清空待执行动作。", clear=True)
        elif ground and bench and bench not in ACTIVE:
            self._finish(f"地面动作已结束（{bench}），已清空待执行动作。", clear=True)

    def _finish(self, message, clear=False):
        with self.condition:
            self.current = None
            self.last = message
            if clear:
                self.pending.clear()
