"""Bind model plans to a live Assistant 2 session before simulator execution."""
from copy import deepcopy
import json
from pathlib import Path
from secrets import token_urlsafe
import subprocess
import os
from diagnostics.trace import current_id, event, span
from threading import Lock
from time import monotonic

from ros_bridge.psdk_client import BridgeError
from ros_bridge.simulator_client import SimulationError
from ros_bridge.simulator_guard import simulator_state
from .sequence_queue import SequenceQueue, collect_sequence
from .ros_worker import RosWorker
from .plan_filter import NoExecutableActions, filter_basic_plan


class Simulator:
    def __init__(self, python, blocked=lambda: False):
        self.python = python
        self.blocked = blocked
        self.app = Path(__file__).resolve().parents[1]
        self.lock = Lock()
        self.pending = {}
        self.process = None
        self.active = False
        self.cancelled = False
        self.queue = SequenceQueue()
        self.worker = RosWorker(self.python,self.app,'simulation')

    def status(self):
        try:
            result = simulator_state()
        except BridgeError as error:
            result = {'ready': False, 'reason': str(error), 'state': None}
        with self.lock:
            return {**result, 'executing': self.active, 'queue':self.queue.snapshot()}

    def prepare(self, plan):
        if not self.active:
            self.queue.clear()
        state = simulator_state()
        flying = state.get('state', {}).get('flying')
        plan, discarded = filter_basic_plan(plan, 'air' if flying is True else 'ground' if flying is False else None)
        if not plan['steps']:
            raise NoExecutableActions(discarded)
        if not self.active:
            self.queue.set(plan)
        now = monotonic()
        key = token_urlsafe(18)
        with self.lock:
            self.pending = {id_: entry for id_, entry in self.pending.items() if entry[2] > now}
            if len(self.pending) >= 32:
                self.pending.pop(next(iter(self.pending)))
            self.pending[key] = (deepcopy(plan), state['session_id'], now + 90)
        return {'plan_id': key, 'plan': plan, 'simulation': True, 'label': '执行仿真', 'discarded_steps': discarded}

    def discard(self, key):
        with self.lock:
            removed = self.pending.pop(key,None)
            if removed is not None and not self.pending and not self.active:self.queue.clear()

    def execute(self, request):
        event('flight.execute.start', execution_mode='simulation', plan_id=request.get('plan_id'))
        if request.get('mode') != 'simulation' or request.get('confirmed') is not True:
            raise SimulationError('请在仿真模式提交指令。')
        key = request.get('plan_id')
        if not isinstance(key, str):
            raise SimulationError('仿真计划不存在。')
        with self.lock:
            if self.active:
                raise SimulationError('已有仿真动作正在执行。')
            entry = self.pending.pop(key, None)
            if entry is None or entry[2] <= monotonic():
                raise SimulationError('仿真计划已使用或过期，请重新生成。')
            self.active, self.cancelled = True, False
        succeeded = False
        try:
            plan, session_id, _ = entry
            simulator_state(session_id)
            self.queue.set(plan, active=True)
            with self.lock:
                if self.blocked():
                    raise SimulationError('停止并降落正在执行，请等待飞控确认落地。')
                if self.cancelled:
                    raise SimulationError('仿真执行已停止。')
                with span('flight.process.spawn'):
                    process=self.worker.start()
                    if process is None:
                        process = subprocess.Popen([self.python, '-m', 'ros_bridge.simulator_client'],
                                                   cwd=self.app, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                                   stderr=subprocess.PIPE, text=True,
                                                   env=dict(os.environ,UAV_TRACE_ID=current_id(),UAV_COMPONENT='simulator_client'))
                self.process = process
            try:
                output, errors = collect_sequence(process, {'plan': plan, 'session_id': session_id}, self.queue, 420)
            except subprocess.TimeoutExpired:
                raise SimulationError('仿真执行超时，已停止后续指令。')
            print(errors.strip(), flush=True)
            if process.returncode:
                lines = errors.strip().splitlines()
                raise SimulationError(lines[-1] if lines else '仿真执行已停止。')
            result = json.loads(output)
            if result.get('succeeded') is not True or result.get('completed') != plan['steps']:
                raise SimulationError('仿真动作回执与提交计划不一致。')
            self.queue.finish(True)
            succeeded = True
            return result
        finally:
            event('flight.execute.end', execution_mode='simulation', plan_id=key,
                  outcome='ok' if succeeded else 'error')
            if not succeeded:
                self.queue.finish(False)
            with self.lock:
                self.process, self.active = None, False

    def stop(self):
        self.queue.finish(False)
        with self.lock:
            self.pending.clear()
            self.cancelled = True
            if self.process is not None and self.process.poll() is None:
                self.process.terminate()
        return {'stopped': True}
