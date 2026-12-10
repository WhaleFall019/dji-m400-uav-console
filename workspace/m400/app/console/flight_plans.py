"""Confirm and execute basic aircraft plans with their typed parameters."""
from copy import deepcopy
import json
import math
from pathlib import Path
from secrets import token_urlsafe
import subprocess
from threading import Lock
from time import monotonic

from ros_bridge.psdk_client import LocalController
from ros_bridge.simulator_client import SimulationError
from .sequence_queue import SequenceQueue, collect_sequence
from .plan_filter import NoExecutableActions, filter_basic_plan


class FlightPlans:
    def __init__(self, status, simulator, python, blocked=lambda: False):
        self.status = status
        self.simulator = simulator
        self.python = python
        self.blocked = blocked
        self.app = Path(__file__).resolve().parents[1]
        self.lock = Lock()
        self.pending = {}
        self.process = None
        self.active = False
        self.current_id = None
        self.cancelled = False
        self.queue = SequenceQueue()

    def altitude(self):
        state = LocalController('/workspace/m400/app/control-ipc/psdk.sock').vehicle_state()
        height = state.get('altitude_fused_m')
        if (state.get('telemetry_ready') is not True or type(height) not in (int,float)
                or not math.isfinite(height)):
            raise SimulationError('飞控融合高度遥测尚未就绪。')
        return height

    def prepare(self, plan):
        if not self.active:
            self.queue.clear()
        state = self.status()
        plan, discarded = filter_basic_plan(plan, state.get('flight_state'))
        steps = plan['steps']
        if not steps:
            raise NoExecutableActions(discarded)
        if not self.active:
            self.queue.set(plan)
        first = next((s['action'] for s in steps if s['action'] != 'wait'), 'wait')
        now = monotonic()
        with self.lock:
            self.pending = {k:v for k,v in self.pending.items() if v[1] > now}
            if len(self.pending) >= 32:
                self.pending.pop(next(iter(self.pending)))
            key = token_urlsafe(18)
            self.pending[key] = deepcopy(plan), now + 90
        return {'plan_id': key, 'plan': plan, 'flight': True, 'label': '执行实机计划',
                'discarded_steps': discarded,
                'required_state': 'ground' if first == 'takeoff' else 'air' if first != 'wait' else None}

    def execute(self, request):
        if request.get('confirmed') is not True or request.get('mode') != 'flight':
            raise SimulationError('请提交当前实机计划。')
        key = request.get('plan_id')
        if not isinstance(key, str):
            raise SimulationError('实机计划编号无效。')
        with self.lock:
            if self.active:
                raise SimulationError('已有实机计划正在执行。')
            entry = self.pending.pop(key, None)
            if entry is None or entry[1] <= monotonic():
                raise SimulationError('计划已使用或过期，请重新生成。')
            self.active, self.cancelled = True, False
            self.current_id = key
        succeeded = False
        try:
            if self.simulator.status().get('ready'):
                raise SimulationError('DJI Assistant 2 仿真仍在运行，请结束仿真后执行实机任务。')
            state = self.status()
            if not state.get('ready') or state.get('bench_queue', {}).get('current') or state.get('bench_queue', {}).get('pending'):
                raise SimulationError('飞控未就绪或已有无桨任务。')
            plan = entry[0]
            expected = state.get('flight_state')
            if expected not in ('ground', 'air'):
                raise SimulationError('当前飞控状态不允许执行实机计划。')
            for step in plan['steps']:
                action = step['action']
                if action == 'takeoff':
                    if expected != 'ground':
                        raise SimulationError('起飞前飞机必须在地面。')
                    expected = 'air'
                elif action in ('land', 'return_home'):
                    if expected != 'air':
                        raise SimulationError('降落或返航前飞机必须在空中。')
                    expected = 'ground'
                elif action != 'wait' and expected != 'air':
                    raise SimulationError('移动、悬停和旋转需要飞机在空中。')
            origin = self.altitude()
            self.queue.set(plan, active=True)
            with self.lock:
                if self.blocked():
                    raise SimulationError('停止并降落正在执行，请等待飞控确认落地。')
                if self.cancelled:
                    raise SimulationError('实机计划已停止，后续动作已取消。')
                process = subprocess.Popen([self.python, '-m', 'ros_bridge.flight_client'], cwd=self.app,
                                           stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
                self.process = process
            output, errors = collect_sequence(process, {'plan':plan, 'origin_altitude_m':origin}, self.queue, 420)
            print(errors.strip(), flush=True)
            if process.returncode:
                raise SimulationError(errors.strip().splitlines()[-1] if errors.strip() else '实机任务未完成。')
            result = json.loads(output)
            if result.get('succeeded') is not True or result.get('completed') != plan['steps']:
                raise SimulationError('实机执行回执与提交计划不一致。')
            self.queue.finish(True)
            succeeded = True
            return result
        except subprocess.TimeoutExpired:
            raise SimulationError('实机计划执行超时，后续动作已停止。')
        finally:
            if not succeeded:
                self.queue.finish(False)
            with self.lock:
                self.process, self.active = None, False
                self.current_id = None

    def stop(self, plan_id=None):
        with self.lock:
            if plan_id is not None and plan_id != self.current_id:
                return {'stopped':False}
            self.queue.finish(False)
            self.pending.clear()
            self.cancelled = True
            if self.process is not None and self.process.poll() is None:
                self.process.terminate()
        return {'stopped': True}
