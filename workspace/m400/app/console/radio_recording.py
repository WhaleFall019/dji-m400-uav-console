"""Continuously segment and recognize Mic 3 on the Manifold over DJI MOP."""
from array import array
from collections import deque
from queue import Queue, Empty, Full
import struct
from secrets import token_hex
from threading import Event, Lock, Thread
from time import monotonic


class Listener:
    def __init__(self, microphone, recognize):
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
            self.events.append({'sequence':self.sequence, **result})

    def record(self):
        try:
            self.microphone.stream(self)
        finally:
            self.done.set()
            self.stopped.set()
            self.started.set()

    def write(self, data):
        if self.stopped.is_set() or monotonic() - self.last_poll > 10:
            raise BrokenPipeError
        rate = int(self.headers['X-Audio-Sample-Rate'])
        floating = self.headers.get('X-Audio-Format') == 'f32le'
        width = 4 if floating else 2
        size = rate // 40 * width
        self.buffer.extend(data)
        while len(self.buffer) >= size:
            frame = bytes(self.buffer[:size])
            del self.buffer[:size]
            pcm = array('f' if floating else 'h')
            pcm.frombytes(frame)
            power = sum(float(v)*v for v in pcm) / len(pcm)
            loud = power >= (0.0001 if floating else 0.0001 * 32768**2)
            if not self.frames:
                self.preroll.append(frame)
                self.loud = self.loud + 1 if loud else 0
                if self.loud >= 3:
                    self.frames = list(self.preroll)
                    self.preroll.clear()
                continue
            self.frames.append(frame)
            self.quiet = 0 if loud else self.quiet + 1
            pause = 48 if len(self.frames) - self.quiet >= 120 else 24
            if self.quiet >= pause:
                audio = b''.join(self.frames[:len(self.frames)-max(0,self.quiet-6)])
                try:
                    self.audio.put_nowait((audio, rate, width))
                except Full:
                    self.emit({'error':'上一条指令正在识别，请稍后再说。'})
                self.frames = []
                self.loud = self.quiet = 0
            elif len(self.frames) >= 1200:
                self.frames = []
                self.loud = self.quiet = 0
                self.emit({'error':'单句录音超过 30 秒，请分句下达指令。'})

    def decode(self):
        while not self.stopped.is_set():
            try:
                data, rate, width = self.audio.get(timeout=0.5)
            except Empty:
                continue
            header = struct.pack('<4sI4s4sIHHIIHH4sI', b'RIFF',36+len(data),b'WAVE',b'fmt ',16,
                                 3 if width==4 else 1,1,rate,rate*width,width,width*8,b'data',len(data))
            try:
                result = self.recognize(header + data)
                if not self.stopped.is_set():
                    self.emit({'transcript':result})
            except (ValueError, OSError, RuntimeError) as error:
                self.emit({'error':str(error)})


class RadioRecording:
    def __init__(self, microphone, recognizer, asr_lock, blocked=lambda: False):
        self.microphone, self.recognizer, self.asr_lock = microphone, recognizer, asr_lock
        self.blocked = blocked
        self.lock = Lock()
        self.current = None

    def recognize(self, audio):
        with self.asr_lock:
            return self.recognizer.transcribe(audio)

    def start(self):
        with self.lock:
            if self.blocked():
                raise ValueError('停止并降落正在执行，请等待飞控确认落地。')
            if self.current is not None and not self.current[1].done.is_set():
                raise ValueError('妙算已在监听，请先停止当前监听。')
            key = token_hex(16)
            capture = Listener(self.microphone, self.recognize)
            self.current = key, capture
        capture.started.wait(5)
        if capture.error or not capture.headers.get('X-Audio-Sample-Rate'):
            capture.stopped.set()
            raise ValueError(capture.error or '妙算麦克风启动超时。')
        return {'recording_id':key}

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
            return {'listening':not capture.stopped.is_set(),
                    'events':[v for v in capture.events if v['sequence'] > after]}

    def stop(self, request=None, wait=True):
        with self.lock:
            if self.current is None:
                return {'stopped':True}
            if request and request.get('recording_id') != self.current[0]:
                raise ValueError('监听会话已结束。')
            _, capture = self.current
            capture.stopped.set()
        if wait:
            capture.done.wait(4)
        return {'stopped':True}
