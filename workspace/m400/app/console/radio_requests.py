"""Idempotent asynchronous requests from the M400 DJI MOP transport."""
from concurrent.futures import ThreadPoolExecutor
from threading import Lock, Thread
from time import monotonic, sleep
import json
import re
from urllib.request import Request, urlopen
from urllib.error import HTTPError

ALLOWED = {'/api/m400/flight/plan', '/api/m400/flight/execute', '/api/m400/flight/stop',
           '/api/m400/emergency-land',
           '/api/m400/bench/execute',
           '/api/m400/simulator/plan', '/api/m400/simulator/execute', '/api/m400/simulator/stop',
           '/api/m4e/bench/stop', '/api/m4e/plan', '/api/plan',
           '/api/m400/record/start', '/api/m400/record/stop', '/api/m400/record/poll'}
ALLOWED.add('/api/m400/record/upload')
ALLOWED.update({'/api/m400/vision/detect','/api/m400/vision/ping','/api/m400/vision/stop'})
ALLOWED.update({'/api/m400/vision/simulator/ping','/api/m400/vision/simulator/stop'})


class RadioRequests:
    def __init__(self):
        self.lock = Lock()
        self.jobs = {}
        self.pool = ThreadPoolExecutor(max_workers=6, thread_name_prefix='radio')
        self.priority_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='landing')
        Thread(target=self.watch_link, daemon=True).start()

    def watch_link(self):
        while True:
            sleep(1)
            with self.lock:
                lost = [v for v in self.jobs.values() if v[4] == '/api/m400/flight/execute'
                        and not v[2].done() and monotonic() - v[3] > 8]
                for entry in lost:
                    entry[4] = None
            if lost:
                for entry in lost:
                    plan_id = json.loads(entry[1])[1].get('plan_id')
                    self.forward('/api/m400/flight/stop', {'plan_id':plan_id})

    @staticmethod
    def forward(path, body):
        request = Request('http://127.0.0.1:18104' + path,
                          data=json.dumps(body).encode(),
                          headers={'Content-Type':'application/json', 'Origin':'http://127.0.0.1:18104'})
        try:
            with urlopen(request, timeout=450) as response:
                return response.status, json.load(response)
        except HTTPError as error:
            try:
                return error.code, json.load(error)
            except ValueError:
                return error.code, {'error':'妙算执行端未返回有效回执。'}
        except (OSError, ValueError):
            return 502, {'error':'妙算执行端回执中断，请核对任务状态。'}

    def request(self, request):
        key, path, body = (request.get(k) for k in ('id', 'path', 'body'))
        if (not isinstance(key, str) or not re.fullmatch('[a-f0-9]{32}', key)
                or path not in ALLOWED or not isinstance(body, dict)):
            raise ValueError('无效的图传请求。')
        signature = json.dumps((path, body), sort_keys=True)
        with self.lock:
            now = monotonic()
            self.jobs = {k:v for k,v in self.jobs.items()
                         if now - v[3] < (5 if v[4] in {'/api/m400/record/poll','/api/m400/vision/ping','/api/m400/vision/simulator/ping'} or
                            v[4] == '/api/m400/record/upload' and json.loads(v[1])[1].get('op') == 'chunk'
                            else 600) or not v[2].done()}
            entry = self.jobs.get(key)
            if entry is None:
                priority = path == '/api/m400/emergency-land'
                stopping = path.endswith('/stop') or path == '/api/m400/emergency-land'
                if not priority and (len(self.jobs) >= 256 or sum(not v[2].done() for v in self.jobs.values()) >= (6 if stopping else 4)):
                    return {'id':key, 'done':True, 'status':429, 'body':{'error':'图传任务繁忙。'}}
                executor = self.priority_pool if priority else self.pool
                entry = [now, signature, executor.submit(self.forward, path, body), now, path]
                self.jobs[key] = entry
            if entry[1] != signature:
                raise ValueError('请求编号已被另一项操作使用。')
            entry[3] = now
            future = entry[2]
            if not future.done():
                return {'id':key, 'done':False}
            status, result = future.result()
            return {'id':key, 'done':True, 'status':status, 'body':result}
