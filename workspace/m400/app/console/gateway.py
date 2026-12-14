from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock
from urllib.error import URLError
from urllib.request import Request, urlopen
import json
import os
import re
import sys
import hashlib
from time import perf_counter, monotonic_ns

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from diagnostics.trace import current_id, event, scope, span, start_retention
from diagnostics.system_state import snapshot, versions
from diagnostics.model_stream import consume
from diagnostics.delivery import transport_scope,metadata,record as delivery_record

from audio.device_microphone import DeviceMicrophone
from audio.speech import SpeechRecognizer
from console.m4e_control import ControlError, PlanControl
from console.motion_plans import MotionPlans
from console.simulator import Simulator
from console.flight_plans import FlightPlans
from console.radio_requests import RadioRequests
from console.radio_recording import RadioRecording
from console.voice_planning import VoicePlanning
from console.emergency_landing import EmergencyLanding
from console.audio_uploads import AudioUploads
from console.vision_control import VisionControl, contains_vision
from skills.runtime import RuntimeSkills,contains_skill
from planner.compact_plan import render_plan, request_plan
from console.plan_filter import admit_preview
from ros_bridge.json_to_ros2 import Ros2PlanClient
from ros_bridge.motion_client import MotionError
from ros_bridge.psdk_client import BridgeError, LocalController
from ros_bridge.simulator_client import SimulationError
from ros_bridge.simulator_guard import simulator_state


MODEL_URL = "http://127.0.0.1:18714"
MODEL_NAME = "qwen3-1.7b-v9"
PREVIEW_ATTEMPTS = 3
MAX_AUDIO = 8 * 1024 * 1024
MAX_JSON = 8192
CONTROL_PAGE = Path(__file__).resolve().with_name("m4e.html").read_bytes()
MODEL_ACTIVITY_LOCK=Lock()
MODEL_ACTIVITY=0


def model_content(payload, timeout):
    global MODEL_ACTIVITY
    payload=dict(payload,stream=True)
    prompt=json.dumps(payload.get('messages'),ensure_ascii=False)
    with MODEL_ACTIVITY_LOCK:
        MODEL_ACTIVITY+=1
        inflight=MODEL_ACTIVITY
    event('model.request',model=payload.get('model'),max_tokens=payload.get('max_tokens'),
          prompt_sha256=hashlib.sha256(prompt.encode()).hexdigest(),prompt_chars=len(prompt),inflight=inflight)
    request = Request(
        MODEL_URL + "/v1/chat/completions",
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json",'X-Request-ID':current_id()},
    )
    try:
        with span('model.http'):
            with urlopen(request, timeout=max(timeout, 60)) as response:
                content,metadata=consume(response)
        event('model.compute',**metadata)
        return content
    finally:
        with MODEL_ACTIVITY_LOCK:MODEL_ACTIVITY-=1


def complete(text):
    payload = {
        "model": MODEL_NAME,
        "messages": [{"role": "user", "content": text + "\n/no_think"}],
        "max_tokens": 48,
        "temperature": 0,
    }
    return model_content(payload, timeout=120)


def preview(text, basic=False, source='text_or_other'):
    started = perf_counter()
    event('plan.start', text=text, basic=basic, source=source, system=snapshot())
    feedback = ""
    for attempt in range(PREVIEW_ATTEMPTS):
        event('plan.attempt_start', attempt=attempt+1)
        payload = request_plan(text, feedback, attempt=attempt, basic=basic)
        payload.update(model=MODEL_NAME, stream=False)
        raw = model_content(payload, timeout=90)
        with span('plan.validate',attempt=attempt+1):
            result = render_plan(raw, text)
        event('plan.attempt', attempt=attempt+1, raw=raw, plan=result.get('plan'),
              retry=result.get('retry', False), analysis=result.get('analysis'))
        if not result.pop("retry", False):
            break
        feedback = result["analysis"]
    event('plan.end', duration_ms=round((perf_counter()-started)*1000,3), attempts=attempt+1)
    return {
        **result,
        "input_text": text,
        "raw": raw,
        "seconds": round(perf_counter() - started, 3),
    }


def prepare_preview(server, text, mode, context=None, pre_preview=None):
    context = dict(context or {}, mode=mode)
    if mode not in ('flight','simulation') or not isinstance(text,str) or not text.strip() or len(text)>500 or '\r' in text or '\n' in text:
        raise SimulationError('请输入当前模式的单行指令。')
    if not context.get('vision_epoch'):context['vision_epoch'] = server.vision.status().get('epoch')
    executor = server.flight if mode == 'flight' else server.simulator
    skills = server.skills if mode == 'flight' else server.sim_skills
    if not executor.active:executor.queue.clear()
    result = dict(pre_preview) if isinstance(pre_preview, dict) else preview(text.strip(), basic=True, source=context.get('source','text_or_other'))
    if result.get('plan') is not None:
        def prepare(plan):
            if contains_skill(plan):return skills.prepare(plan,context)
            if mode == 'flight' and contains_vision(plan):return server.vision.prepare(plan,context)
            return executor.prepare(plan)
        admit_preview(result, 'flight_plan' if mode == 'flight' else 'simulation_plan', prepare)
    if context.get('source') == 'onboard_voice':
        candidate = result.get('flight_plan') or result.get('simulation_plan') or {}
        event('plan.admission',plan_id=candidate.get('plan_id'),executable=bool(candidate.get('plan_id')),
              plan=candidate.get('plan'),analysis=result.get('analysis'),discarded_steps=result.get('discarded_steps'))
    return result


def discard_voice_preview(server, result, mode):
    if not result:return
    proposal = result.get('flight_plan') or result.get('simulation_plan') or {}
    key = proposal.get('plan_id')
    if not key:return
    if key.startswith(('skill_','simskill_')):
        executor = server.skills if mode == 'flight' else server.sim_skills
    elif key.startswith('vision_'):
        executor = server.vision if mode == 'flight' else server.sim_vision
    else:executor = server.flight if mode == 'flight' else server.simulator
    executor.discard(key)


class Handler(BaseHTTPRequestHandler):
    def respond(self, status, value, content_type="application/json; charset=utf-8"):
        self.trace_status = status
        if status>=400 and isinstance(value,dict):event('http.rejected',path=self.path,status=status,error=value.get('error'))
        if self.command == 'POST' and self.path != '/api/m400/radio' and isinstance(value, dict):
            value = dict(value)
            value.setdefault('trace_id',current_id())
        serialized_at=monotonic_ns()
        body = value if isinstance(value, bytes) else json.dumps(value, ensure_ascii=False).encode("utf-8")
        delivered=value.get('body',value) if isinstance(value,dict) else {}
        context=metadata()
        if isinstance(value,dict) and self.path=='/api/m400/radio':context['rpc_id']=value.get('id',context.get('rpc_id',''))
        delivery_record('radio.http.serialized',delivered,**context,bytes=len(body),status=status,
                        serialize_ms=round((monotonic_ns()-serialized_at)/1e6,3))
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        writing_at=monotonic_ns()
        try:
            self.wfile.write(body)
        except OSError as error:
            delivery_record('radio.http.write.error',delivered,**context,error=type(error).__name__,status=status)
            raise
        delivery_record('radio.http.write.end',delivered,**context,bytes=len(body),status=status,
                        write_ms=round((monotonic_ns()-writing_at)/1e6,3))

    def do_GET(self):
        if self.path in {"/", "/m4e", "/m4e/", "/m400", "/m400/"}:
            request_path = Path("/workspace/m400/app/control-ipc/psdk-start.request")
            try:
                os.close(os.open(request_path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644))
            except FileExistsError:
                pass
            except OSError as error:
                self.log_error("Could not request PSDK recovery: %s", error)
            self.respond(200, CONTROL_PAGE, "text/html; charset=utf-8")
        elif self.path == "/api/m4e/status":
            status = self.server.m4e_control.status()
            status["mic_status"] = self.server.microphone.status()
            status["battery_percent"] = self.server.telemetry.battery_percent()
            status["simulator"] = self.server.simulator.status()
            if isinstance(status["simulator"].get("queue"), dict):
                sim_q = status["simulator"]["queue"]
                sim_pending = self.server.voice_planning.pending_steps("simulation")
                if sim_pending:
                    sim_q["steps"] = list(sim_q.get("steps") or []) + sim_pending
                sim_q["queued_commands"] = self.server.voice_planning.pending_items("simulation")
            status['flight_executing'] = self.server.flight.active or status.get('native_takeoff_active',False)
            status['vision'] = self.server.vision.status()
            status['skills'] = self.server.skills.catalog()
            status['flight_queue'] = self.server.flight.queue.snapshot()
            flt_pending = self.server.voice_planning.pending_steps("flight")
            if flt_pending:
                status['flight_queue']['steps'] = list(status['flight_queue'].get('steps') or []) + flt_pending
            status['flight_queue']['queued_commands'] = self.server.voice_planning.pending_items("flight")
            status['landing'] = self.server.landing.snapshot()
            status['bench_voice_ready'] = status['ready'] and status['flight_state'] in ('ground', 'motors_on_ground')
            self.respond(200, status)
        elif self.path == "/health":
            try:
                with urlopen(MODEL_URL + "/health", timeout=2) as response:
                    model_ready = response.status == 200
            except (URLError, TimeoutError):
                model_ready = False
            self.respond(200 if model_ready else 503, {"asr": "ready", "model": "ready" if model_ready else "loading"})
        else:
            self.respond(404, {"error": "Unknown endpoint."})

    def do_POST(self):
        noisy = self.path in {'/api/m400/radio','/api/m400/record/poll',
                             '/api/m400/diagnostics/tasks','/api/m400/diagnostics/task',
                             '/api/m400/vision/ping','/api/m400/vision/simulator/ping'}
        start = monotonic_ns()
        with scope(self.headers.get('X-UAV-Trace')),transport_scope(self.headers.get('X-UAV-RPC'),self.headers.get('X-UAV-Exchange'),self.path):
            if not noisy: event('http.request', path=self.path)
            try:
                self._do_POST()
            finally:
                if not noisy:
                    event('http.response', path=self.path, status=getattr(self,'trace_status',500),
                          duration_ms=round((monotonic_ns()-start)/1e6,3))

    def _do_POST(self):
        if self.path == '/api/m400/radio':
            try:
                if self.headers.get('Origin') != 'http://127.0.0.1:18104':
                    self.respond(403, {'error':'图传来源无效。'})
                    return
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= MAX_JSON:
                    raise ValueError('图传请求过长。')
                request = json.loads(self.rfile.read(length))
                if not isinstance(request, dict):
                    raise ValueError('图传请求必须是 JSON 对象。')
                with transport_scope(request.get('id'),self.headers.get('X-UAV-Exchange'),request.get('path','')):
                    result=self.server.radio.request(request)
                    self.respond(200,result)
            except (ValueError, TypeError) as error:
                self.log_error('UAV radio request rejected: %s', error)
                self.respond(400, {'error':str(error)})
            return
        if self.path in {"/api/m4e/plan", "/api/m4e/execute", "/api/m4e/microphone", "/api/m4e/bench/stop",
                         '/api/m400/flight/plan', '/api/m400/flight/execute', '/api/m400/flight/stop',
                         '/api/m400/record/start', '/api/m400/record/stop', '/api/m400/record/poll',
                         '/api/m400/record/upload',
                         '/api/m400/diagnostics/event',
                         '/api/m400/diagnostics/tasks', '/api/m400/diagnostics/task',
                         '/api/m400/emergency-land',
                         '/api/m400/bench/execute',
                         '/api/m400/vision/detect', '/api/m400/vision/ping', '/api/m400/vision/stop',
                         '/api/m400/vision/simulator/ping', '/api/m400/vision/simulator/stop',
                         "/api/m400/motion/plan", "/api/m400/motion/execute",
                         "/api/m400/simulator/plan", "/api/m400/simulator/execute", "/api/m400/simulator/stop"}:
            self.handle_m4e_control()
            return
        if self.path not in {"/transcribe", "/voice-chat", "/chat", "/api/transcribe", "/api/plan"}:
            self.respond(404, {"error": "Unknown endpoint."})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            is_text = self.path in {"/chat", "/api/plan"}
            limit = MAX_JSON if is_text else MAX_AUDIO
            if not 0 < length <= limit:
                raise ValueError("请输入较短的文字或录音。")
            body = self.rfile.read(length)
            if is_text:
                text = json.loads(body)["text"]
                if not isinstance(text, str) or not text.strip():
                    raise ValueError("请输入要分析的文字。")
                if self.path == "/api/plan":
                    text = text.strip()
                    if len(text) > 500 or "\r" in text or "\n" in text:
                        raise ValueError("请输入 1～500 字的单行指令。")
                    self.respond(200, preview(text))
                else:
                    self.respond(200, {"reply": complete(text)})
                return
            with self.server.asr_lock:
                result = self.server.recognizer.transcribe(body)
            if self.path == "/voice-chat":
                result["reply"] = complete(result["corrected_text"])
            self.respond(200, result)
        except (ValueError, KeyError, TypeError) as error:
            self.respond(400, {"error": str(error)})
        except (URLError, TimeoutError, OSError) as error:
            self.respond(503, {"error": str(error)})

    def handle_m4e_control(self):
        host = self.headers.get("Host", "")
        origin = self.headers.get("Origin", "")
        if not re.fullmatch(r"(?:127\.0\.0\.1|localhost)(?::[1-9][0-9]{0,4})?", host) or origin != f"http://{host}":
            self.respond(403, {"error": "请从妙算控制页发起请求。"})
            return
        if self.path == "/api/m4e/microphone":
            self.server.microphone.stream(self)
            return
        if self.path == "/api/m4e/bench/stop":
            self.respond(202, self.server.m4e_control.force_stop())
            return
        executing = False
        execution_succeeded = False
        voice_task = None
        request = {}
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if self.headers.get_content_type() != "application/json" or not 0 < length <= MAX_JSON:
                raise ValueError
            request = json.loads(self.rfile.read(length))
            if not isinstance(request, dict):
                raise ValueError
            if isinstance(request.get('client_delivery'),dict):
                delivery={k:v for k,v in request['client_delivery'].items()
                          if k in {'delivery_id','rpc_id','exchange_id'} and isinstance(v,str) and re.fullmatch('[a-f0-9]{32}',v)}
                event('rc.plan.delivery_ack',client_clock='android',**delivery)
            if isinstance(request.get('client_transport'),list):
                allowed={'lock_wait_start_ns','lock_acquired_ns','connect_start_ns','connect_end_ns','write_start_ns','write_end_ns',
                         'read_start_ns','first_byte_ns','read_end_ns','attempt_end_ns','attempt','write_bytes','read_bytes','status','done'}
                for attempt in request['client_transport'][-4:]:
                    if not isinstance(attempt,dict):continue
                    points={k:v for k,v in attempt.items() if k in allowed and type(v) in (int,float,bool) and 0<=v<=10**18}
                    for key in ('rpc_id','path','error','snapshot_phase'):
                        if isinstance(attempt.get(key),str):points[key]=attempt[key][:100]
                    for key in ('mop','delivery'):
                        if isinstance(attempt.get(key),dict):
                            points[key]={k:v for k,v in attempt[key].items() if k in {'rpc_id','exchange_id','delivery_id','selected_mono_ns'}
                                         and (type(v) is int or isinstance(v,str) and re.fullmatch('[a-f0-9]{32}',v))}
                    event('rc.transport.attempt',client_clock='android_elapsedRealtime',client_points=points)
            if isinstance(request.get('client_timing'), dict):
                timing = {k:v for k,v in request['client_timing'].items()
                          if isinstance(k,str) and len(k)<60 and type(v) in (int,float) and 0<=v<=600000}
                if timing: event('rc.timing', path=self.path, durations_ms=timing, clock='rc_local_duration')
            if self.path.endswith('/execute'):
                if self.server.landing.snapshot()['active']:
                    raise SimulationError('停止并降落正在执行，请等待飞控确认落地。')
                executing = self.server.execution_lock.acquire(blocking=False)
                if not executing:
                    raise SimulationError('已有飞控任务正在执行。')
                if (not str(request.get('plan_id','')).startswith(('vision_','skill_','simskill_'))
                        and self.server.vision.status().get('active')):
                    raise SimulationError('人员跟踪或侦察正在执行，请先停止视觉任务。')
                planner = getattr(self.server,'voice_planning',None)
                if planner:voice_task = planner.claim(request)
            if self.path == '/api/m400/diagnostics/event':
                name=request.get('event_name')
                if name in {'rc.voice_dropped','rc.plan_received','rc.rpc_failed'}:
                    event(name,reason=str(request.get('reason',''))[:300])
                result = {'recorded':True}
            elif self.path in {'/api/m400/diagnostics/tasks','/api/m400/diagnostics/task'}:
                from diagnostics.report import query
                result=query(Path(os.environ.get('UAV_LOG_DIR','/workspace/m400/logs/runtime')),
                             trace_id=request.get('trace_id') if self.path.endswith('/task') else None,
                             limit=request.get('limit',10),list_only=self.path.endswith('/tasks'))
            elif self.path == '/api/m400/bench/execute':
                with self.server.m4e_control.lock:
                    entry = self.server.m4e_control.plans.get(request.get('plan_id'))
                    if entry is None or entry[0] != 'bench_motor_stop':
                        raise SimulationError('M400 无桨测试禁止启动电机，仅允许停机请求。')
                result = self.server.m4e_control.execute(request)
            elif self.path == '/api/m400/emergency-land':
                if request.get('mode') not in ('flight', 'simulation'):
                    raise SimulationError('请指定实机或仿真模式。')
                def stop_tasks():
                    self.server.skills.clear()
                    self.server.sim_skills.clear()
                    try:
                        self.server.vision.stop()
                    except (BridgeError, SimulationError):
                        pass  # The priority landing still cancels native following.
                    try:self.server.sim_vision.stop()
                    except (BridgeError, SimulationError):pass
                    self.server.flight.stop()
                    self.server.simulator.stop()
                    self.server.radio_recording.stop(wait=False)
                    self.server.audio_uploads.clear()
                    with self.server.m4e_control.lock:
                        self.server.m4e_control.plans.clear()
                result = self.server.landing.start(stop_tasks)
                if result.get('queued') is not True:
                    raise SimulationError('飞控拒绝降落请求，' + result.get('reason', 'unknown'))
            elif self.path == '/api/m400/flight/plan':
                if request.get('mode') != 'flight':raise SimulationError('请输入实机模式的单行指令。')
                result = prepare_preview(self.server,request.get('text'),'flight',request)
            elif self.path == '/api/m400/flight/execute':
                if str(request.get('plan_id','')).startswith('skill_'):
                    result = self.server.skills.execute(request)
                elif str(request.get('plan_id','')).startswith('vision_'):
                    result = self.server.vision.execute(request)
                else:
                    result = self.server.flight.execute(request)
            elif self.path == '/api/m400/flight/stop':
                result = self.server.flight.stop(request.get('plan_id'))
                if result.get('stopped'):self.server.voice_planning.clear_pending('flight_stopped')
                if self.server.vision.status().get('active'):
                    self.server.vision.stop()
            elif self.path == '/api/m400/vision/detect':
                result = self.server.vision.detect(request)
            elif self.path == '/api/m400/vision/ping':
                result = self.server.vision.heartbeat(request)
            elif self.path == '/api/m400/vision/stop':
                result = self.server.vision.stop()
            elif self.path == '/api/m400/vision/simulator/ping':
                result = self.server.sim_vision.heartbeat(request)
            elif self.path == '/api/m400/vision/simulator/stop':
                result = self.server.sim_vision.stop()
            elif self.path == '/api/m400/record/start':
                if self.server.landing.snapshot()['active']:
                    raise SimulationError('停止并降落正在执行，请等待飞控确认落地。')
                if not self.server.m4e_control.status().get('ready'):
                    raise SimulationError('飞控链路尚未就绪。')
                result = self.server.radio_recording.start(request)
            elif self.path == '/api/m400/record/stop':
                result = self.server.radio_recording.stop(request)
            elif self.path == '/api/m400/record/poll':
                result = self.server.radio_recording.poll(request)
            elif self.path == '/api/m400/record/upload':
                result = self.server.audio_uploads.request(request)
            elif self.path == "/api/m400/simulator/stop":
                result = self.server.simulator.stop()
                self.server.voice_planning.clear_pending('simulation_stopped')
                self.server.sim_skills.clear()
                self.server.sim_vision.stop()
            elif self.path == "/api/m400/simulator/execute":
                if str(request.get('plan_id','')).startswith('simskill_'):
                    result = self.server.sim_skills.execute(request)
                else:
                    result = self.server.simulator.execute(request)
            elif self.path == "/api/m400/simulator/plan":
                if request.get('mode') != 'simulation':raise SimulationError('请输入仿真模式的单行指令。')
                result = prepare_preview(self.server,request.get('text'),'simulation',request)
            elif self.path == "/api/m400/motion/plan":
                text = request.get("text")
                if (request.get("mode") != "flight" or not isinstance(text, str) or not text.strip()
                        or len(text) > 500 or "\r" in text or "\n" in text):
                    raise MotionError("请输入飞行模式的单行指令。")
                result = preview(text.strip())
                try:
                    result["motion_plan"] = self.server.motion_plans.prepare(result["plan"])
                except MotionError as error:
                    result["analysis"] = " ".join(filter(None, (result.get("analysis"), str(error))))
            elif self.path == "/api/m400/motion/execute":
                result = self.server.motion_plans.execute(request)
            elif self.path == "/api/m4e/plan":
                mode = request.get("mode", "flight")
                text = request.get("transcript" if mode in ("bench", "bench_voice", "bench_stop") else "text")
                result = self.server.m4e_control.plan(text, mode)
            else:
                result = self.server.m4e_control.execute(request)
            if self.path.endswith('/plan'):
                candidate=result.get('flight_plan') or result.get('simulation_plan') or {}
                event('plan.admission',plan_id=candidate.get('plan_id'),executable=bool(candidate.get('plan_id')),
                      plan=candidate.get('plan'),analysis=result.get('analysis'),discarded_steps=result.get('discarded_steps'))
            execution_succeeded = True
            self.respond(200, result)
        except ControlError as error:
            body = {"error": str(error)}
            if error.code:
                body["code"] = error.code
            if error.model_plan is not None:
                body["model_plan"] = error.model_plan
            self.respond(error.status, body)
        except MotionError as error:
            self.respond(409, {"error": str(error)})
        except (SimulationError, BridgeError) as error:
            self.respond(409, {"error": str(error)})
        except ValueError as error:
            event('http.error',path=self.path,error=str(error)[:300])
            self.respond(400, {"error": "请求必须是 JSON 对象。"})
        except (URLError, TimeoutError, OSError, KeyError, IndexError) as error:
            event('http.error',path=self.path,error=str(error)[:300],error_type=type(error).__name__)
            self.respond(502, {"error": "本机模型暂时无法生成计划。"})
        finally:
            if executing:
                self.server.execution_lock.release()
            if voice_task:self.server.voice_planning.complete(voice_task,success=execution_succeeded)
            elif self.path.endswith('/execute') and getattr(self.server,'voice_planning',None):
                self.server.voice_planning.reject(request)


if __name__ == "__main__":
    start_retention()
    event('runtime.start',versions=versions(),system=snapshot())
    server = ThreadingHTTPServer(("127.0.0.1", 18104), Handler)
    server.microphone = DeviceMicrophone()
    telemetry = LocalController("/workspace/m400/app/control-ipc/psdk.sock")
    server.telemetry = telemetry
    server.landing = EmergencyLanding(telemetry)
    ros_python = "/workspace/m400/app/deployment/ros2-python"
    server.m4e_control = PlanControl(model_content, Ros2PlanClient(telemetry, python=ros_python), MODEL_NAME)
    server.motion_plans = MotionPlans(server.m4e_control.status, ros_python)
    landing_active = lambda: server.landing.snapshot()['active']
    server.simulator = Simulator(ros_python, blocked=landing_active)
    server.flight = FlightPlans(server.m4e_control.status, server.simulator, ros_python, blocked=landing_active)
    server.vision = VisionControl(telemetry,server.m4e_control.status,
        blocked=lambda: landing_active() or server.flight.active or server.simulator.status().get('ready',False))
    server.skills = RuntimeSkills(server.vision)
    server.sim_vision = VisionControl(telemetry,server.m4e_control.status,
        blocked=lambda: landing_active() or server.flight.active or server.simulator.active,
        mode='simulation',simulation_state=simulator_state)
    server.sim_skills = RuntimeSkills(server.sim_vision)
    server.radio = RadioRequests()
    server.recognizer = SpeechRecognizer(Path("/workspace/m400/app/asr-models"))
    server.asr_lock = Lock()
    server.execution_lock = Lock()
    server.voice_planning = VoicePlanning(
        lambda text,mode,pre=None:prepare_preview(server,text,mode,{'source':'onboard_voice'},pre_preview=pre),
        lambda result,mode:discard_voice_preview(server,result,mode),
        busy=lambda:server.execution_lock.locked() or server.flight.active or server.simulator.active,
        blocked=landing_active,
        preplan=lambda text,mode:preview(text.strip(),basic=True,source='onboard_voice'))
    server.radio_recording = RadioRecording(server.microphone, server.recognizer, server.asr_lock,
                                          blocked=landing_active, planning=server.voice_planning)
    server.audio_uploads = AudioUploads(server.radio_recording.recognize)
    print("Paraformer INT8 ready on 127.0.0.1:18104", flush=True)
    server.serve_forever()
