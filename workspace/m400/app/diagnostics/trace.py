"""Bounded, process-safe JSONL on the host workspace, with one clock per boot."""
from contextlib import contextmanager
from contextvars import ContextVar
from datetime import datetime, timezone
import fcntl
import json
import os
from pathlib import Path
import re
import sys
import threading
from time import time
from time import monotonic_ns
from uuid import uuid4

_trace = ContextVar('uav_trace_id', default='')
_step = ContextVar('uav_step_index', default=None)
_warned = False
MAX_BYTES = 20 * 1024 * 1024
BACKUPS = 9
TASK_MAX_BYTES = 2 * 1024 * 1024
try:
    BUILD_ID=json.loads((Path(__file__).resolve().parents[1]/'deployment/build-info.json').read_text()).get('build_id','0.8.7-task-logs')
except (OSError,ValueError):BUILD_ID='0.8.7-task-logs'
try:
    BOOT_ID = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
except OSError:
    BOOT_ID = 'unknown'


def valid_id(value):
    return value if isinstance(value, str) and re.fullmatch('[a-f0-9]{32}', value) else ''


def current_id():
    return _trace.get() or valid_id(os.environ.get('UAV_TRACE_ID'))


def set_step(index):
    _step.set(index)


@contextmanager
def scope(value=None):
    token = _trace.set(valid_id(value) or current_id() or uuid4().hex)
    step_token = _step.set(None)
    try:
        yield current_id()
    finally:
        _trace.reset(token)
        _step.reset(step_token)


def event(stage, *, trace_id=None, at_ns=None, task_file=True, **fields):
    global _warned
    now = monotonic_ns()
    record = dict(fields, schema=1, ts=datetime.now(timezone.utc).isoformat(timespec='milliseconds'),
                  mono_ns=now if at_ns is None else int(at_ns), recorded_mono_ns=now,
                  boot_id=BOOT_ID, pid=os.getpid(), component=os.environ.get('UAV_COMPONENT', 'gateway'),
                  build_id=os.environ.get('UAV_BUILD_ID',BUILD_ID),step_index=_step.get(),
                  trace_id=valid_id(trace_id) or current_id(), stage=stage)
    try:
        data = (json.dumps(record, ensure_ascii=False, default=str) + '\n').encode()
        if len(data) > 16384:
            record = {k:v for k,v in record.items() if k not in ('raw', 'text', 'plan')}
            record['detail_truncated'] = True
            data = (json.dumps(record, ensure_ascii=False, default=str) + '\n').encode()
        directory = Path(os.environ.get('UAV_LOG_DIR', '/workspace/m400/logs/runtime'))
        directory.mkdir(parents=True, exist_ok=True)
        lock_fd = os.open(directory / 'events.lock', os.O_CREAT | os.O_WRONLY, 0o600)
        try:
            fcntl.flock(lock_fd, fcntl.LOCK_EX)
            path = directory / 'events.jsonl'
            if path.exists() and path.stat().st_size + len(data) > MAX_BYTES:
                for n in range(BACKUPS, 0, -1):
                    source = path if n == 1 else path.with_name(path.name + '.' + str(n - 1))
                    if source.exists():
                        source.replace(path.with_name(path.name + '.' + str(n)))
            fd = os.open(path, os.O_APPEND | os.O_CREAT | os.O_WRONLY, 0o640)
            try:
                os.write(fd, data)
            finally:
                os.close(fd)
            if record['trace_id'] and task_file:
                tasks=directory/'tasks'/record['ts'][:10]
                tasks.mkdir(parents=True,exist_ok=True)
                task=tasks/(record['trace_id']+'.jsonl')
                # Preserve the beginning of a task when a caller emits runaway diagnostics.
                if not task.exists() or task.stat().st_size+len(data)<=TASK_MAX_BYTES:
                    task_fd=os.open(task,os.O_APPEND|os.O_CREAT|os.O_WRONLY,0o660)
                    try:
                        os.fchmod(task_fd,0o660)
                        os.write(task_fd,data)
                    finally:os.close(task_fd)
        finally:
            os.close(lock_fd)
    except (OSError, ValueError, TypeError) as error:
        # A full disk must not alter command admission or stop processing.
        if not _warned:
            _warned = True
            print('UAV_TRACE_WRITE_FAILED ' + str(error), file=sys.stderr, flush=True)


def prune_tasks(directory, keep=2000, days=30):
    paths=sorted(Path(directory).glob('tasks/*/*.jsonl'),key=lambda p:p.stat().st_mtime,reverse=True)
    cutoff=time()-days*86400
    for index,path in enumerate(paths):
        if index>=keep or path.stat().st_mtime<cutoff:
            path.unlink(missing_ok=True)


def start_retention():
    def worker():
        while True:
            try:prune_tasks(os.environ.get('UAV_LOG_DIR','/workspace/m400/logs/runtime'))
            except OSError as error:print('UAV_LOG_RETENTION_FAILED '+str(error),file=sys.stderr,flush=True)
            threading.Event().wait(3600)
    threading.Thread(target=worker,daemon=True,name='log-retention').start()


@contextmanager
def span(stage, **fields):
    start = monotonic_ns()
    event(stage + '.start', **fields)
    try:
        yield
    except BaseException as error:
        event(stage + '.end', duration_ms=round((monotonic_ns()-start)/1e6, 3),
              outcome='error', error=str(error)[:300], **fields)
        raise
    else:
        event(stage + '.end', duration_ms=round((monotonic_ns()-start)/1e6, 3), outcome='ok', **fields)
