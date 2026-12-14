"""Track the ordered actions and consume live executor progress."""
from copy import deepcopy
import json
from threading import Lock, Thread
import subprocess


class SequenceQueue:
    def __init__(self):
        self.lock = Lock()
        self.value = {'steps':[], 'index':0, 'active':False, 'failed':False, 'stage':None}

    def set(self, plan, active=False):
        with self.lock:
            self.value = {'steps':deepcopy(plan['steps']), 'index':0, 'active':active, 'failed':False, 'stage':None}

    def advance(self, index):
        with self.lock:
            if self.value['active'] and self.value['index'] == index:
                self.value['index'] += 1
                self.value['stage'] = None

    def stage(self, index, stage):
        if stage not in ('taking_off','target_height'):
            return
        with self.lock:
            if self.value['active'] and self.value['index'] == index:
                self.value['stage'] = stage

    def clear(self):
        self.set({'steps': []})

    def finish(self, success):
        with self.lock:
            self.value.update(active=False, failed=not success)

    def snapshot(self):
        with self.lock:
            return deepcopy(self.value)


def collect_sequence(process, payload, queue, timeout):
    if hasattr(process,'collect'):return process.collect(payload,queue,timeout)
    errors = []
    def drain():
        for line in process.stderr:
            if line.startswith('BASIC_STEP_DONE '):
                try:
                    queue.advance(int(line.split()[1]))
                except ValueError:
                    pass
            elif line.startswith('BASIC_STAGE '):
                try:
                    event = json.loads(line[len('BASIC_STAGE '):])
                    queue.stage(event['index'], event['stage'])
                except (ValueError, KeyError, TypeError):
                    pass
            else:
                errors.append(line)
    reader = Thread(target=drain, daemon=True)
    reader.start()
    try:
        try:
            process.stdin.write(json.dumps(payload))
            process.stdin.close()
        except BrokenPipeError:
            # Cancellation may terminate the executor before it reads its plan.
            pass
        process.wait(timeout=timeout)
        reader.join(timeout=3)
        return process.stdout.read(), ''.join(errors)
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        reader.join(timeout=3)
        try:
            process.stdin.close()
        except BrokenPipeError:
            pass
        process.stderr.close()
        process.stdout.close()
