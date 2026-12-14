"""Idempotent asynchronous requests from the M400 DJI MOP transport."""
from concurrent.futures import ThreadPoolExecutor
from threading import Lock, Thread
from time import monotonic, monotonic_ns, sleep
import json
import re
from urllib.request import Request, urlopen
from urllib.error import HTTPError
from diagnostics.trace import event, scope, span
from diagnostics.delivery import transport_scope,metadata,record

ALLOWED = {'/api/m400/flight/plan', '/api/m400/flight/execute', '/api/m400/flight/stop',
           '/api/m400/emergency-land',
           '/api/m400/bench/execute',
           '/api/m400/simulator/plan', '/api/m400/simulator/execute', '/api/m400/simulator/stop',
           '/api/m4e/bench/stop', '/api/m4e/plan', '/api/plan',
           '/api/m400/record/start', '/api/m400/record/stop', '/api/m400/record/poll'}
ALLOWED.add('/api/m400/record/upload')
ALLOWED.add('/api/m400/diagnostics/event')
ALLOWED.update({'/api/m400/diagnostics/tasks','/api/m400/diagnostics/task'})
ALLOWED.update({'/api/m400/vision/detect','/api/m400/vision/ping','/api/m400/vision/stop'})
ALLOWED.update({'/api/m400/vision/simulator/ping','/api/m400/vision/simulator/stop'})


class RadioRequests:
    def __init__(self):
        self.lock = Lock()
        self.jobs = {}
        self.pool = ThreadPoolExecutor(max_workers=6, thread_name_prefix='radio')
        self.priority_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='landing')
        Thread(target=self.watch_link, daemon=True).start()

    def dispatch(self,path,body,queued_ns,rpc_id='',exchange_id=''):
        with scope(body.get('trace_id')),transport_scope(rpc_id,exchange_id,path):
            event('radio.worker.start',trace_id=rpc_id,task_file=False,rpc_id=rpc_id,exchange_id=exchange_id,path=path,
                  queue_wait_ms=round((monotonic_ns()-queued_ns)/1e6,3))
            if not path.endswith(('/poll','/ping')):
                event('radio.dispatch',path=path,queue_wait_ms=round((monotonic_ns()-queued_ns)/1e6,3))
            result=self.forward(path,body)
            record('radio.worker.result',result[1],rpc_id=rpc_id,exchange_id=exchange_id,path=path,status=result[0])
            return result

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
                    trace_id=json.loads(entry[1])[1].get('trace_id')
                    event('flight.link_timeout',trace_id=trace_id,plan_id=plan_id,last_poll_gap_ms=round((monotonic()-entry[3])*1000,3))
                    self.forward('/api/m400/flight/stop', {'plan_id':plan_id,'trace_id':trace_id})

    @staticmethod
    def forward(path, body):
        with scope(body.get('trace_id')):
            if path not in {'/api/m400/record/poll','/api/m400/vision/ping','/api/m400/vision/simulator/ping'}:
                with span('radio.forward', path=path):
                    return RadioRequests._forward(path, body)
            return RadioRequests._forward(path, body)

    @staticmethod
    def _forward(path, body):
        from diagnostics.trace import current_id
        request = Request('http://127.0.0.1:18104' + path,
                          data=json.dumps(body).encode(),
                          headers={'Content-Type':'application/json', 'Origin':'http://127.0.0.1:18104',
                                   'X-UAV-Trace':current_id(),
                                   'X-UAV-RPC':metadata().get('rpc_id',''),
                                   'X-UAV-Exchange':metadata().get('exchange_id','')})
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
        if path=='/api/m400/record/poll':
            # Polls read a replayable snapshot. Return the current value in this
            # exchange rather than caching a pre-completion snapshot behind a job.
            exchange_id=metadata().get('exchange_id','')
            with transport_scope(key,exchange_id,path):
                event('radio.attempt.received',trace_id=key,task_file=False,rpc_id=key,exchange_id=exchange_id,path=path,cache_hit=False,inline=True)
                status,result=self.forward(path,body)
                record('radio.worker.result',result,rpc_id=key,exchange_id=exchange_id,path=path,status=status,inline=True)
                record('radio.reply.ready',result,rpc_id=key,exchange_id=exchange_id,path=path,status=status,attempt=1,cache_hit=False,inline=True)
                return {'id':key,'done':True,'status':status,'body':result}
        signature = json.dumps((path, body), sort_keys=True)
        with self.lock:
            now = monotonic()
            self.jobs = {k:v for k,v in self.jobs.items()
                         if now - v[3] < (5 if v[4] in {'/api/m400/record/poll','/api/m400/vision/ping','/api/m400/vision/simulator/ping'} or
                            v[4] == '/api/m400/record/upload' and json.loads(v[1])[1].get('op') == 'chunk'
                            else 600) or not v[2].done()}
            entry = self.jobs.get(key)
            exchange_id=metadata().get('exchange_id','')
            cache_hit=entry is not None
            event('radio.attempt.received',trace_id=key,task_file=False,rpc_id=key,exchange_id=exchange_id,path=path,
                  cache_hit=cache_hit)
            if entry is None:
                priority = path == '/api/m400/emergency-land'
                stopping = path.endswith('/stop') or path == '/api/m400/emergency-land'
                if not priority and (len(self.jobs) >= 256 or sum(not v[2].done() for v in self.jobs.values()) >= (6 if stopping else 4)):
                    event('radio.rejected',trace_id=body.get('trace_id'),rpc_id=key,reason='busy')
                    return {'id':key, 'done':True, 'status':429, 'body':{'error':'图传任务繁忙。'}}
                executor = self.priority_pool if priority else self.pool
                if path not in {'/api/m400/record/poll','/api/m400/vision/ping','/api/m400/vision/simulator/ping'}:
                    event('radio.received', trace_id=body.get('trace_id'), rpc_id=key, path=path,
                          inflight=sum(not v[2].done() for v in self.jobs.values()),job_cache_size=len(self.jobs))
                entry = [now, signature, executor.submit(self.dispatch, path, body,monotonic_ns(),key,exchange_id), now, path,0]
                self.jobs[key] = entry
            if entry[1] != signature:
                raise ValueError('请求编号已被另一项操作使用。')
            entry[3] = now
            if len(entry)==5:entry.append(0)
            entry[5]+=1
            future = entry[2]
            if not future.done():
                event('radio.reply.pending',trace_id=key,task_file=False,rpc_id=key,exchange_id=exchange_id,path=path,
                      attempt=entry[5],job_age_ms=round((monotonic()-entry[0])*1000,3))
                return {'id':key, 'done':False}
            status, result = future.result()
            record('radio.reply.ready',result,rpc_id=key,exchange_id=exchange_id,path=path,
                   attempt=entry[5],cache_hit=cache_hit,status=status)
            return {'id':key, 'done':True, 'status':status, 'body':result}
