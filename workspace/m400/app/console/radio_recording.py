"""Continuously segment and recognize Mic 3 on the Manifold over DJI MOP."""
from array import array
from collections import deque
import json
from queue import Queue, Empty, Full
import struct
from secrets import token_hex
from threading import Event, Lock, Thread
from time import monotonic, monotonic_ns
from uuid import uuid4
from diagnostics.trace import event, scope, span
from diagnostics.delivery import selected


class Listener:
    def __init__(self, microphone, recognize, *, planning=None, mode=None, recording_id=None):
        self.planning, self.mode, self.recording_id = planning, mode, recording_id
        self.headers = {}
        self.started, self.stopped, self.done = Event(), Event(), Event()
        self.connection = self.wfile = self
        self.error = None
        self.microphone, self.recognize = microphone, recognize
        self.events = deque(maxlen=16)
        self.sequence = 0
        self.lock = Lock()
        self.audio = Queue(maxsize=2)
        self.buffer = bytearray()
        self.preroll = deque(maxlen=32)
        self.frames = []
        self.loud = self.quiet = 0
        self.speech_trace = ''
        self.last_loud_ns = 0
        self.delivered_sequence = 0
        self.samples_processed=0
        self.last_loud_sample=0
        self.last_loud_delivery_ns=0
        self.last_audio_log_ns=0
        self.last_poll = monotonic()
        Thread(target=self.decode, daemon=True).start()
        Thread(target=self.record, daemon=True).start()

    def settimeout(self, _):
        pass

    def send_response(self, _):
        pass

    def send_header(self, key, value):
        self.headers[key] = value

    def end_headers(self):
        self.started.set()

    def respond(self, _, body):
        self.error = body.get('error', '妙算麦克风无法开启。')
        self.started.set()

    def emit(self, result):
        with self.lock:
            self.sequence += 1
            self.events.append({'sequence':self.sequence, 'ready_mono_ns':monotonic_ns(), **result})

    def record(self):
        try:
            self.microphone.stream(self)
        finally:
            self.done.set()
            self.stopped.set()
            self.started.set()
            if self.planning:self.planning.cancel(self)

    def write(self, data):
        if self.stopped.is_set() or monotonic() - self.last_poll > 10:
            raise BrokenPipeError
        rate = int(self.headers['X-Audio-Sample-Rate'])
        floating = self.headers.get('X-Audio-Format') == 'f32le'
        width = 4 if floating else 2
        size = rate // 40 * width
        received_ns=monotonic_ns()
        session=self.headers.get('X-Audio-Session','')
        self.buffer.extend(data)
        while len(self.buffer) >= size:
            frame = bytes(self.buffer[:size])
            del self.buffer[:size]
            self.samples_processed+=rate//40
            sample_time_ns=received_ns-round(len(self.buffer)/width/rate*1e9)
            pcm = array('f' if floating else 'h')
            pcm.frombytes(frame)
            power = sum(float(v)*v for v in pcm) / len(pcm)
            loud = power >= (0.0001 if floating else 0.0001 * 32768**2)
            now_ns = monotonic_ns()
            if loud:
                self.last_loud_ns = sample_time_ns
                self.last_loud_delivery_ns=received_ns
                self.last_loud_sample=self.samples_processed
            if now_ns-self.last_audio_log_ns>=1000000000:
                event('audio.pcm_delivery',trace_id=session,audio_session_id=session,
                      at_ns=received_ns,through_sample_index=self.samples_processed,
                      pending_buffer_samples=len(self.buffer)//width,sample_rate=rate)
                self.last_audio_log_ns=now_ns
            if not self.frames:
                self.preroll.append(frame)
                self.loud = self.loud + 1 if loud else 0
                if self.loud >= 3:
                    self.frames = list(self.preroll)
                    self.preroll.clear()
                    self.speech_trace = uuid4().hex
                    event('speech.start', trace_id=self.speech_trace, at_ns=sample_time_ns-50000000,
                          audio_session_id=session,sample_start_index=self.samples_processed-3*(rate//40),
                          clock='pcm_delivery_estimate',sample_rate=rate,threshold_power=0.0001,
                          pending_buffer_samples=len(self.buffer)//width)
                continue
            self.frames.append(frame)
            self.quiet = 0 if loud else self.quiet + 1
            pause = 48 if len(self.frames) - self.quiet >= 120 else 24
            if self.quiet >= pause:
                audio = b''.join(self.frames[:len(self.frames)-max(0,self.quiet-6)])
                event('speech.end', trace_id=self.speech_trace, at_ns=self.last_loud_ns,
                      audio_session_id=session,last_voiced_sample_index=self.last_loud_sample,
                      pcm_received_mono_ns=self.last_loud_delivery_ns,clock='pcm_delivery_estimate',sample_rate=rate)
                event('speech.segment_ready', trace_id=self.speech_trace,
                      duration_ms=round((now_ns-self.last_loud_ns)/1e6,3),
                      audio_ms=round(len(audio)/width/rate*1000), pause_frames=pause,trigger='tail_silence',
                      quiet_frames=self.quiet,asr_queue_depth=self.audio.qsize())
                try:
                    self.audio.put_nowait((audio, rate, width, self.speech_trace, monotonic_ns()))
                except Full:
                    event('speech.dropped',trace_id=self.speech_trace,reason='asr_queue_full')
                    self.emit({'error':'上一条指令正在识别，请稍后再说。'})
                self.frames = []
                self.loud = self.quiet = 0
            elif len(self.frames) >= 1200:
                event('speech.dropped',trace_id=self.speech_trace,reason='segment_exceeds_30_seconds')
                self.frames = []
                self.loud = self.quiet = 0
                self.emit({'error':'单句录音超过 30 秒，请分句下达指令。'})

    def decode(self):
        while not self.stopped.is_set():
            try:
                data, rate, width, trace_id, queued_ns = self.audio.get(timeout=0.5)
            except Empty:
                continue
            header = struct.pack('<4sI4s4sIHHIIHH4sI', b'RIFF',36+len(data),b'WAVE',b'fmt ',16,
                                 3 if width==4 else 1,1,rate,rate*width,width,width*8,b'data',len(data))
            try:
                with scope(trace_id):
                    event('asr.queue_wait', duration_ms=round((monotonic_ns()-queued_ns)/1e6,3))
                    result = self.recognize(header + data)
                    result = dict(result, trace_id=trace_id)
                    if not self.stopped.is_set():
                        event('speech.transcript_ready', text=result.get('corrected_text') or result.get('raw_text'))
                        self.emit({'transcript':result, 'onboard_planning':self.planning is not None})
                        if self.planning:self.planning.submit(self, result)
            except (ValueError, OSError, RuntimeError) as error:
                event('asr.error',trace_id=trace_id,error=str(error)[:300])
                self.emit({'error':str(error)})


class RadioRecording:
    def __init__(self, microphone, recognizer, asr_lock, blocked=lambda: False, planning=None):
        self.microphone, self.recognizer, self.asr_lock = microphone, recognizer, asr_lock
        self.blocked = blocked
        self.planning = planning
        self.lock = Lock()
        self.current = None

    def recognize(self, audio):
        with span('asr.lock_wait'):
            self.asr_lock.acquire()
        try:
            return self.recognizer.transcribe(audio)
        finally:
            self.asr_lock.release()

    def start(self, request=None):
        request = request or {}
        onboard = request.get('onboard_planning',False)
        mode = request.get('mode')
        if type(onboard) is not bool or onboard and (mode not in ('flight','simulation') or self.planning is None):
            raise ValueError('本机语音规划需要有效的实机或仿真模式。')
        with self.lock:
            if self.blocked():
                raise ValueError('停止并降落正在执行，请等待飞控确认落地。')
            if self.current is not None and not self.current[1].done.is_set():
                raise ValueError('妙算已在监听，请先停止当前监听。')
            key = token_hex(16)
            capture = Listener(self.microphone, self.recognize, planning=self.planning if onboard else None,
                               mode=mode, recording_id=key)
            self.current = key, capture
        capture.started.wait(5)
        if capture.error or not capture.headers.get('X-Audio-Sample-Rate'):
            capture.stopped.set()
            raise ValueError(capture.error or '妙算麦克风启动超时。')
        return {'recording_id':key, 'planning':'onboard' if onboard else 'client', 'voice_protocol':2}

    def poll(self, request):
        with self.lock:
            if self.current is None or request.get('recording_id') != self.current[0]:
                # A console restart invalidates the RC's old recording id.
                # End that polling loop so it cannot block a fresh session.
                return {'listening':False, 'events':[], 'reason':'recording_session_expired'}
            _, capture = self.current
        capture.last_poll = monotonic()
        after = request.get('after', 0)
        if type(after) is not int:
            raise ValueError('监听序号无效。')
        with capture.lock:
            events = []
            total = 256
            for value in capture.events:
                if value['sequence'] <= after:continue
                size = len(json.dumps(value,ensure_ascii=False).encode())+2
                if events and total+size > 24000:break
                events.append(value);total += size
            for value in events:
                if value['sequence'] > capture.delivered_sequence and value.get('transcript'):
                    event('speech.poll_delivery', trace_id=value['transcript'].get('trace_id'),
                          duration_ms=round((monotonic_ns()-value['ready_mono_ns'])/1e6,3),
                          sequence=value['sequence'])
                    capture.delivered_sequence = value['sequence']
            result = {'listening':not capture.stopped.is_set(), 'events':events}
        if capture.planning:
            current = capture.planning.snapshot(capture)
            if (current and not any(v.get('voice_task',{}).get('trace_id')==current['trace_id'] and
                                    v.get('voice_task',{}).get('phase')==current['phase'] for v in events)
                    and total+len(json.dumps(current,ensure_ascii=False).encode()) < 24000):
                result['current_voice_task']=current
        return selected(result,capture.recording_id,after)

    def stop(self, request=None, wait=True):
        with self.lock:
            if self.current is None:
                return {'stopped':True}
            if request and request.get('recording_id') != self.current[0]:
                raise ValueError('监听会话已结束。')
            _, capture = self.current
            capture.stopped.set()
        if capture.planning:capture.planning.cancel(capture)
        if wait:
            capture.done.wait(4)
        return {'stopped':True}
