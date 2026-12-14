"""Start voice planning locally; the RC still owns submitting execution."""
from collections import deque
from dataclasses import dataclass
import json
from queue import Queue
from threading import Condition, RLock, Thread
from time import monotonic, monotonic_ns

from diagnostics.trace import event, scope
from ros_bridge.simulator_client import SimulationError


@dataclass
class VoiceTask:
    capture: object
    trace_id: str
    transcript: dict
    queued_ns: int
    text: str = ''
    phase: str = 'planning'
    expires: float = 0
    preview: dict = None
    pre_preview: dict = None
    planned_steps: list = None
    preplan_done: bool = False
    plan_id: str = None


class VoicePlanning:
    def __init__(self, plan, discard, busy=lambda: False, blocked=lambda: False,
                 preplan=None, max_pending=5, waiting_timeout=120):
        self.plan, self.discard, self.busy, self.blocked = plan, discard, busy, blocked
        self.preplan = preplan
        self.lock = RLock()
        self.changed = Condition(self.lock)
        # Admission permits one active task and a bounded FIFO queue of waiting commands.
        self.work = Queue()
        self.preplan_work = Queue()
        self.active = None
        self.pending_queue = deque()
        self.max_pending = max_pending
        self.waiting_timeout = waiting_timeout
        self.inflight = False
        self.seen = deque(maxlen=128)
        Thread(target=self.run, name='voice-planning', daemon=True).start()
        if self.preplan is not None:
            Thread(target=self.run_preplan, name='voice-preplan', daemon=True).start()

    @property
    def pending(self):
        with self.lock:
            return self.pending_queue[0] if self.pending_queue else None

    @staticmethod
    def live(capture):
        return not capture.stopped.is_set() and monotonic() - capture.last_poll < 10

    def publish(self, task, **data):
        task.capture.emit({'trace_id': task.trace_id, 'voice_task': {
            'trace_id': task.trace_id, 'recording_id': task.capture.recording_id,
            'mode': task.capture.mode, 'text': task.text, **data}})

    def pending_steps(self, mode=None):
        """Return pre-planned action steps for all queued mid-flight commands so RC/UI queue.steps shows them."""
        with self.lock:
            now = monotonic()
            steps = []
            for task in self.pending_queue:
                if mode and task.capture.mode != mode:
                    continue
                if not self.live(task.capture) or now >= task.expires:
                    continue
                if task.planned_steps:
                    steps.extend(task.planned_steps)
            return steps

    def pending_items(self, mode=None):
        """Return queued mid-flight voice commands (including those still being pre-planned)."""
        with self.lock:
            now = monotonic()
            items = []
            for idx, task in enumerate(self.pending_queue, 1):
                if mode and task.capture.mode != mode:
                    continue
                if not self.live(task.capture) or now >= task.expires:
                    continue
                items.append({
                    'trace_id': task.trace_id,
                    'text': task.text,
                    'phase': task.phase,
                    'position': idx,
                    'planned': bool(task.planned_steps),
                })
            return items

    def run_preplan(self):
        """Pre-parse queued voice commands into typed steps while the current flight executes."""
        while True:
            task = self.preplan_work.get()
            try:
                with self.lock:
                    if task not in self.pending_queue or not self.live(task.capture):
                        continue
                with scope(task.trace_id):
                    result = self.preplan(task.text, task.capture.mode)
                    steps = (result.get('plan') or {}).get('steps') if isinstance(result, dict) else None
                    with self.lock:
                        task.pre_preview = result
                        task.preplan_done = True
                        if isinstance(steps, list) and steps:
                            task.planned_steps = list(steps)
                            event('voice.plan.preplanned', recording_id=task.capture.recording_id,
                                  mode=task.capture.mode, step_count=len(steps))
                        elif task in self.pending_queue:
                            # No executable steps (e.g. filler/unsupported); drop from queue immediately.
                            self.pending_queue.remove(task)
                            reason = 'no_executable_steps'
                            event('voice.plan.dropped', reason=reason, recording_id=task.capture.recording_id)
                            self.publish(task, phase='dropped', reason=reason,
                                         error=(result or {}).get('analysis') or '本句没有可执行动作，未加入指令队列。')
                        self.changed.notify_all()
            except Exception as error:
                with scope(task.trace_id):
                    event('voice.plan.preplan_error', error=str(error)[:200])
                with self.lock:
                    task.preplan_done = True
                    self.changed.notify_all()
            finally:
                self.preplan_work.task_done()

    def submit(self, capture, transcript):
        trace_id = transcript['trace_id']
        key = (capture.recording_id, trace_id)
        text = (transcript.get('corrected_text') or transcript.get('raw_text') or transcript.get('text') or '').strip()
        with scope(trace_id):
            expired = None
            with self.lock:
                if key in self.seen or not self.live(capture):
                    return
                self.seen.append(key)
                if self.active and self.active.phase == 'ready' and monotonic() >= self.active.expires:
                    expired, self.active = self.active, None
            if expired:
                self.discard(expired.preview, expired.capture.mode)
                self.publish(expired, phase='error', error='语音计划已过期，请重新下达指令。')
            with self.lock:
                task = VoiceTask(capture, trace_id, transcript, monotonic_ns(), text=text)
                if not text or all(c in '嗯呃哦啊额唔…，。！？、,.!? \t\r\n' for c in text):
                    reason = 'empty_voice'
                elif self.blocked():
                    reason = 'priority_action_active'
                elif len(self.pending_queue) >= self.max_pending:
                    reason = 'waiting_slot_full'
                elif self.active or self.inflight or self.busy() or self.pending_queue:
                    task.phase = 'waiting'
                    task.expires = monotonic() + self.waiting_timeout
                    self.pending_queue.append(task)
                    position = len(self.pending_queue)
                    event('voice.plan.queued', recording_id=capture.recording_id, mode=capture.mode,
                          waiting=True, queue_position=position)
                    event('voice.plan.waiting', recording_id=capture.recording_id, mode=capture.mode,
                          preceding_trace_id=self.active.trace_id if self.active else None,
                          queue_position=position, timeout_ms=self.waiting_timeout * 1000)
                    self.publish(task, phase='waiting', queue_position=position)
                    if self.preplan is not None:
                        self.preplan_work.put_nowait(task)
                    self.work.put_nowait(task)
                    self.changed.notify_all()
                    return
                else:
                    self.active = task
                    self.inflight = True
                    event('voice.plan.queued', recording_id=capture.recording_id, mode=capture.mode)
                    self.publish(task, phase='planning')
                    self.work.put_nowait(task)
                    return
            event('voice.plan.dropped', reason=reason, recording_id=capture.recording_id)
            self.publish(task, phase='dropped', reason=reason,
                         error={'empty_voice': '未听到可提交的指令。',
                                'priority_action_active': '停止或降落正在执行，本句未提交。',
                                'waiting_slot_full': f'指令队列已满（最多等待 {self.max_pending} 条），本句未提交。'}[reason])

    def _cancel_single_pending(self, task, reason):
        try:
            self.pending_queue.remove(task)
        except ValueError:
            return
        with scope(task.trace_id):
            event('voice.plan.waiting_cancelled', reason=reason, recording_id=task.capture.recording_id)
            self.publish(task, phase='error', reason=reason, error='等待的指令已取消，请重新下达指令。')

    def activate(self, task):
        with self.changed:
            while task in self.pending_queue:
                reason = ('voice_session_expired' if not self.live(task.capture)
                          else 'priority_action_active' if self.blocked()
                          else 'waiting_expired' if monotonic() >= task.expires else None)
                if reason:
                    self._cancel_single_pending(task, reason)
                    self.changed.notify_all()
                    return False
                if (self.pending_queue[0] is task and self.active is None
                        and not self.inflight and not self.busy()):
                    self.pending_queue.popleft()
                    self.active = task
                    self.inflight = True
                    task.phase = 'planning'
                    event('voice.plan.promoted', recording_id=task.capture.recording_id,
                          waiting_ms=round((monotonic_ns() - task.queued_ns) / 1e6, 3))
                    self.publish(task, phase='planning')
                    break
                self.changed.wait(.05)
            return self.active is task and self.live(task.capture)

    def run(self):
        while True:
            task = self.work.get()
            preview = None
            try:
                with scope(task.trace_id):
                    if not self.activate(task):
                        continue
                    event('voice.plan.worker', queue_wait_ms=round((monotonic_ns() - task.queued_ns) / 1e6, 3),
                          recording_id=task.capture.recording_id, mode=task.capture.mode)
                    text = task.text
                    pre = task.pre_preview if task.preplan_done else None
                    try:
                        preview = self.plan(text, task.capture.mode, pre) if pre is not None else self.plan(text, task.capture.mode)
                    except TypeError:
                        preview = self.plan(text, task.capture.mode)
                    preview = dict(preview, trace_id=task.trace_id)
                    executable = preview.get('flight_plan') or preview.get('simulation_plan')
                    if executable:
                        executable.update(trace_id=task.trace_id, voice_session_id=task.capture.recording_id)
                    if len(json.dumps(preview, ensure_ascii=False).encode()) > 20000:
                        raise SimulationError('规划结果过长，本条语音计划未提交。')
                    with self.lock:
                        if self.active is not task or not self.live(task.capture):
                            self.discard(preview, task.capture.mode)
                            preview = None
                            continue
                        task.preview = preview
                        task.plan_id = executable.get('plan_id') if executable else None
                        task.phase = 'ready'
                        task.expires = monotonic() + 20
                        event('voice.plan.ready', executable=bool(task.plan_id), plan_id=task.plan_id,
                              recording_id=task.capture.recording_id, mode=task.capture.mode)
                        self.publish(task, phase='ready', preview=preview)
                        if not task.plan_id:
                            self.active = None
            except Exception as error:
                with scope(task.trace_id):
                    if preview:
                        self.discard(preview, task.capture.mode)
                    event('voice.plan.error', error=str(error)[:300], error_type=type(error).__name__)
                    with self.lock:
                        if self.active is task and self.live(task.capture):
                            self.publish(task, phase='error', error=str(error)[:300])
                        if self.active is task:
                            self.active = None
            finally:
                with self.lock:
                    if self.active is task and task.phase == 'planning':
                        self.active = None
                    self.inflight = False
                    self.changed.notify_all()
                self.work.task_done()

    def claim(self, request):
        """Bind execution to one live recording, mode, trace and prepared plan."""
        with self.lock:
            task = self.active
            owned = task is not None and task.plan_id == request.get('plan_id')
            if not request.get('voice_session_id') and not owned:
                return None
            if (not owned or task.phase != 'ready' or not self.live(task.capture)
                    or monotonic() >= task.expires
                    or request.get('confirmed') is not True
                    or request.get('voice_session_id') != task.capture.recording_id
                    or request.get('trace_id') != task.trace_id or request.get('mode') != task.capture.mode):
                raise SimulationError('语音计划已失效或与当前监听会话不一致，请重新下达指令。')
            task.phase = 'executing'
            event('voice.plan.claimed', trace_id=task.trace_id, plan_id=task.plan_id)
            return task

    def snapshot(self, capture):
        with self.lock:
            task = self.active
            if task is None or task.phase == 'executing':
                task = self.pending_queue[0] if self.pending_queue else None
            if task is None or task.capture is not capture or not self.live(capture):
                return None
            if task.phase not in ('waiting', 'planning', 'ready') or (
                    task.phase in ('waiting', 'ready') and monotonic() >= task.expires):
                return None
            result = {'trace_id': task.trace_id, 'recording_id': capture.recording_id,
                      'mode': capture.mode, 'phase': task.phase, 'text': task.text}
            if task.phase == 'ready':
                result['preview'] = task.preview
            elif task.phase == 'waiting':
                result['queue_position'] = 1
            return result

    def complete(self, task, success=True):
        if task is None:
            return
        with self.lock:
            if self.active is task:
                self.active = None
            if not success:
                self.clear_pending('previous_execution_failed')
            self.changed.notify_all()
        self.discard(task.preview, task.capture.mode)
        event('voice.plan.released', trace_id=task.trace_id, plan_id=task.plan_id, success=success)

    def clear_pending(self, reason='cancelled', capture=None):
        with self.lock:
            remaining = deque()
            cancelled = []
            while self.pending_queue:
                task = self.pending_queue.popleft()
                if capture is None or task.capture is capture:
                    cancelled.append(task)
                else:
                    remaining.append(task)
            self.pending_queue = remaining
            for task in cancelled:
                with scope(task.trace_id):
                    event('voice.plan.waiting_cancelled', reason=reason, recording_id=task.capture.recording_id)
                    self.publish(task, phase='error', reason=reason, error='等待的指令已取消，请重新下达指令。')
            self.changed.notify_all()

    def reject(self, request):
        if not isinstance(request, dict):
            return
        with self.lock:
            task = self.active
            if (task is None or task.phase != 'ready' or task.plan_id != request.get('plan_id')
                    or task.trace_id != request.get('trace_id')
                    or task.capture.recording_id != request.get('voice_session_id')
                    or task.capture.mode != request.get('mode')):
                return
            self.active = None
            self.clear_pending('previous_execution_rejected')
            self.discard(task.preview, task.capture.mode)
            event('voice.plan.cancelled', trace_id=task.trace_id, reason='execute_rejected', plan_id=task.plan_id)

    def cancel(self, capture):
        with self.lock:
            self.clear_pending('listening_stopped', capture=capture)
            task = self.active
            if task is None or task.capture is not capture:
                return
            # Stopping the microphone does not cancel an action already running.
            if task.phase == 'executing':
                return
            self.active = None
            self.changed.notify_all()
            event('voice.plan.cancelled', trace_id=task.trace_id, phase=task.phase,
                  recording_id=capture.recording_id)
            if task.preview:
                self.discard(task.preview, capture.mode)
