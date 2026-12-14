"""Warm isolated ROS executors with the existing one-shot cancellation fallback."""
import atexit
import json
import os
import select
from queue import Queue,Empty
import subprocess
from threading import Event,Lock,Thread
from uuid import uuid4
from diagnostics.trace import current_id,event

class RosWorker:
    def __init__(self,python,app,mode):
        self.python,self.app,self.mode=python,app,mode
        self.lock=Lock();self.ready=Event();self.process=None;self.warming=False
        atexit.register(self.close)
        self.warm()

    def warm(self):
        with self.lock:
            if self.warming or self.process is not None and self.process.poll() is None:return
            self.warming=True;self.ready.clear()
        def prepare():
            child=None
            try:
                child=subprocess.Popen([self.python,'-m','ros_bridge.sequence_worker',self.mode],cwd=self.app,
                    stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,bufsize=1,
                    env=dict(os.environ,UAV_PERSISTENT_ROS='1',UAV_TRACE_ID='',UAV_COMPONENT='ros_worker'))
                # Consume the startup handshake outside the command path.
                if not select.select([child.stdout],[],[],8)[0] or child.stdout.readline().strip()!='WORKER_READY':raise RuntimeError('warmup failed')
                with self.lock:self.process=child;self.ready.set()
                event('ros.worker.ready',worker_pid=child.pid,execution_mode=self.mode,task_file=False)
            except Exception as error:
                event('ros.worker.warmup_failed',execution_mode=self.mode,error_type=type(error).__name__,task_file=False)
                if child is not None and child.poll() is None:child.kill()
            finally:
                with self.lock:self.warming=False
        Thread(target=prepare,name='ros-warm-'+self.mode,daemon=True).start()

    def start(self):
        with self.lock:
            child=self.process
            if self.ready.is_set() and child is not None and child.poll() is None:
                event('ros.worker.reuse',worker_pid=child.pid,execution_mode=self.mode)
                return Job(self,child)
        self.warm()
        event('ros.worker.fallback',execution_mode=self.mode)
        return None

    def close(self):
        with self.lock:
            child=self.process;self.process=None;self.ready.clear()
        if child is not None and child.poll() is None:child.terminate()

class Job:
    def __init__(self,owner,child):
        self.owner,self.child=owner,child;self.returncode=None;self.cancelled=False
    def poll(self):
        return self.returncode if self.returncode is not None else self.child.poll()
    def terminate(self):
        self.cancelled=True
        self.owner.close()
    def kill(self):
        self.cancelled=True
        if self.child.poll() is None:self.child.kill()
    def collect(self,payload,queue,timeout):
        key=uuid4().hex;errors=[];output=Queue(maxsize=1)
        def drain():
            for line in self.child.stderr:
                if line.rstrip()=='BASIC_TASK_END '+key:break
                if line.startswith('BASIC_STEP_DONE '):
                    try:queue.advance(int(line.split()[1]))
                    except ValueError:pass
                elif line.startswith('BASIC_STAGE '):
                    try:
                        value=json.loads(line[len('BASIC_STAGE '):]);queue.stage(value['index'],value['stage'])
                    except (ValueError,TypeError,KeyError):pass
                else:errors.append(line)
        reader=Thread(target=drain,daemon=True);reader.start()
        def receive():
            try:output.put(self.child.stdout.readline())
            except (OSError,ValueError):output.put('')
        response=Thread(target=receive,daemon=True);response.start()
        try:
            if self.cancelled:raise BrokenPipeError('task cancelled')
            self.child.stdin.write(json.dumps({'id':key,'trace_id':current_id(),'payload':payload},ensure_ascii=False)+'\n')
            self.child.stdin.flush()
            try:line=output.get(timeout=timeout)
            except Empty:raise subprocess.TimeoutExpired('ros worker',timeout)
            reply=json.loads(line)
            if reply.get('id')!=key:raise ValueError('ROS worker reply mismatch')
            self.returncode=reply.get('code',2)
            if self.returncode:
                self.terminate();errors.append(reply.get('error','ROS task failed'))
            reader.join(timeout=1)
            return json.dumps(reply.get('result',{}),ensure_ascii=False),''.join(errors)
        except subprocess.TimeoutExpired:
            self.terminate();raise
        except (BrokenPipeError,OSError,ValueError) as error:
            self.returncode=2;self.terminate()
            return '{}',str(error)
        finally:
            if self.cancelled:
                try:self.child.wait(timeout=3)
                except subprocess.TimeoutExpired:self.child.kill()
            response.join(timeout=1);reader.join(timeout=1)
