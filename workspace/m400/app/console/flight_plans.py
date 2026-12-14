"""Confirm and execute basic aircraft plans with their typed parameters."""
from copy import deepcopy
import json
import math
from pathlib import Path
from secrets import token_urlsafe
import subprocess
import os
from threading import Lock
from time import monotonic

from ros_bridge.psdk_client import LocalController
from ros_bridge.simulator_client import SimulationError
from .sequence_queue import SequenceQueue, collect_sequence
from .ros_worker import RosWorker
from .plan_filter import NoExecutableActions, filter_basic_plan
from diagnostics.trace import current_id, event, span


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
        self.current_trace_id=None
        self.queue = SequenceQueue()
        self.worker = RosWorker(self.python,self.app,'flight')

    def altitude(self):
        state = LocalController('/workspace/m400/app/control-ipc/psdk.sock').vehicle_state()
        event('native.telemetry_snapshot',state={k:state.get(k) for k in ('sdk_ready','telemetry_ready','flight_state',
              'altitude_fused_m','yaw_deg','velocity_valid','velocity_health','velocity_neu_mps','velocity_mono_ns')})
        height = state.get('altitude_fused_m')
        if (state.get('telemetry_ready') is not True or type(height) not in (int,float)
                or not math.isfinite(height)):
            raise SimulationError('飞控融合高度遥测尚未就绪。')
        return height

    def prepare(self, plan):
        event('flight.prepare.start')
        if not self.active:
            self.queue.clear()
        with span('flight.prepare.state'):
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
        event('flight.prepare.end', plan_id=key, steps=len(steps))
        return {'plan_id': key, 'plan': plan, 'flight': True, 'trace_id':current_id(), 'label': '执行实机计划',
                'discarded_steps': discarded,
                'required_state': 'ground' if first == 'takeoff' else 'air' if first != 'wait' else None}

    def discard(self, key):
        with self.lock:
            removed = self.pending.pop(key,None)
            if removed is not None and not self.pending and not self.active:self.queue.clear()

    def execute(self, request):
        event('flight.execute.start', plan_id=request.get('plan_id'))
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
            self.current_trace_id=current_id()
        succeeded = False
        try:
            with span('flight.preflight.simulator'):
                simulator_ready = self.simulator.status().get('ready')
            if simulator_ready:
                raise SimulationError('DJI Assistant 2 仿真仍在运行，请结束仿真后执行实机任务。')
            with span('flight.preflight.state'):
                state = self.status()
            if state.get('native_takeoff_active'):
                raise SimulationError('原生起飞仍在执行，请等待飞控完成起飞。')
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
            with span('flight.preflight.altitude'):
                origin = self.altitude()
            self.queue.set(plan, active=True)
            with self.lock:
                if self.blocked():
                    raise SimulationError('停止并降落正在执行，请等待飞控确认落地。')
                if self.cancelled:
                    raise SimulationError('实机计划已停止，后续动作已取消。')
                with span('flight.process.spawn'):
                    process=self.worker.start()
                    if process is None:
                        process = subprocess.Popen([self.python, '-m', 'ros_bridge.flight_client'], cwd=self.app,
                                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                                                   env=dict(os.environ,UAV_TRACE_ID=current_id(),UAV_COMPONENT='flight_client'))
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
            event('flight.execute.end', plan_id=key, outcome='ok')
            return result
        except subprocess.TimeoutExpired:
            raise SimulationError('实机计划执行超时，后续动作已停止。')
        finally:
            if not succeeded:
                event('flight.execute.end', plan_id=key, outcome='error')
                self.queue.finish(False)
            with self.lock:
                self.process, self.active = None, False
                self.current_id = None
                self.current_trace_id=None

    def stop(self, plan_id=None):
        with self.lock:
            if plan_id is not None and plan_id != self.current_id:
                return {'stopped':False}
            self.queue.finish(False)
            self.pending.clear()
            self.cancelled = True
            event('flight.cancel',trace_id=self.current_trace_id,plan_id=self.current_id)
            if self.process is not None and self.process.poll() is None:
                self.process.terminate()
        return {'stopped': True}
