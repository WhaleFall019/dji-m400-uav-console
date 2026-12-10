"""Bounded, ordered audio uploads over the existing small MOP JSON frames."""
import base64
from secrets import token_hex
from threading import Lock
from time import monotonic


class AudioUploads:
    def __init__(self, recognize, maximum=8 * 1024 * 1024):
        self.recognize, self.maximum = recognize, maximum
        self.lock = Lock()
        self.current = None

    def clear(self):
        with self.lock:
            self.current = None

    def request(self, request):
        with self.lock:
            if self.current and monotonic() - self.current['updated'] > 60:
                self.current = None
            operation = request.get('op')
            if operation == 'begin':
                size = request.get('size')
                if type(size) is not int or not 0 < size <= self.maximum:
                    raise ValueError('请选择不超过 8 MiB 的录音。')
                if self.current:
                    raise ValueError('上一份录音仍在上传，请稍后重试。')
                self.current = {'upload_id':token_hex(16), 'size':size,
                                'data':bytearray(), 'updated':monotonic()}
                return {'upload_id':self.current['upload_id'], 'offset':0}
            entry = self.current
            if entry is None or request.get('upload_id') != entry['upload_id']:
                raise ValueError('录音上传已结束或过期，请重新选择录音。')
            entry['updated'] = monotonic()
            if operation == 'chunk':
                offset, encoded = request.get('offset'), request.get('data')
                if type(offset) is not int or offset < 0 or not isinstance(encoded, str) or not 0 < len(encoded) <= 5464:
                    raise ValueError('录音分片格式无效。')
                data = base64.b64decode(encoded, validate=True)
                end = offset + len(data)
                if not 0 < len(data) <= 4096 or end > entry['size']:
                    raise ValueError('录音分片超过文件范围。')
                if offset == len(entry['data']):
                    entry['data'].extend(data)
                elif end > len(entry['data']) or bytes(entry['data'][offset:end]) != data:
                    raise ValueError('录音分片顺序不正确，请重新上传。')
                return {'upload_id':entry['upload_id'], 'offset':len(entry['data'])}
            if operation != 'finish' or len(entry['data']) != entry['size']:
                raise ValueError('录音尚未完整上传。')
            audio = bytes(entry['data'])
            self.current = None
        return self.recognize(audio)
