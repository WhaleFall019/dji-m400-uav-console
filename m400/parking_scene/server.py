"""Local-only scene server. This process never sends real flight commands."""
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from pathlib import Path
from threading import Thread
from time import monotonic, sleep
from urllib.parse import urlsplit
from urllib.error import HTTPError
import argparse
import json
import mimetypes

from world import ParkingWorld
from agent import QwenAgent, ModelDecisionError


ROOT = Path(__file__).resolve().parent


class Handler(BaseHTTPRequestHandler):
    def reply(self, code, value, content_type='application/json; charset=utf-8'):
        body = value if isinstance(value,bytes) else json.dumps(value,ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header('Content-Type',content_type)
        self.send_header('Content-Length',str(len(body)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        self.end_headers()
        try:self.wfile.write(body)
        except (BrokenPipeError,ConnectionResetError):pass

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == '/api/state':
            self.reply(200,self.server.world.snapshot());return
        if path == '/api/health':
            self.reply(200,{'backend':'local_scene','qwen':self.server.agent.health(),
                           'model':self.server.agent.model,'model_label':self.server.agent.label,
                           'thinking':self.server.agent.thinking,
                           'real_flight':False});return
        if path == '/api/report':
            state = self.server.world.snapshot()
            self.reply(200,{'scene':state,'model_inputs':self.server.model_inputs});return
        file = (ROOT/'web'/('index.html' if path=='/' else path.lstrip('/'))).resolve()
        if not file.is_relative_to(ROOT/'web') or not file.is_file():
            self.reply(404,{'error':'页面不存在。'});return
        content_type = {'js':'text/javascript','css':'text/css','html':'text/html'}.get(file.suffix[1:]) or mimetypes.guess_type(file.name)[0] or 'application/octet-stream'
        self.reply(200,file.read_bytes(),content_type)

    def do_POST(self):
        if self.headers.get('Origin') not in (None, 'http://'+self.headers.get('Host','')):
            self.reply(403,{'error':'请从本地场景页面操作。'});return
        try:
            length = int(self.headers.get('Content-Length','0'))
            if not 0 < length <= 4096:raise ValueError('请求过长。')
            body = json.loads(self.rfile.read(length))
            if not isinstance(body,dict):raise ValueError('请求格式无效。')
            world = self.server.world
            if self.path == '/api/reset':
                seed = body.get('seed')
                if seed is not None and (type(seed) is not int or not 0<=seed<1000000):raise ValueError('布局种子无效。')
                world.reset(seed);self.server.model_inputs=[]
            elif self.path == '/api/target':
                world.start(body.get('target'),'manual')
            elif self.path == '/api/move':
                if world.mode == 'qwen' and world.phase == 'running':raise ValueError('Qwen 正在执行，请先停止任务。')
                world.command(body.get('action'),body.get('vehicle_id'))
            elif self.path == '/api/stop':
                world.stop()
            elif self.path == '/api/settings':
                speed = body.get('speed')
                if type(speed) not in (int,float) or not 1<=speed<=10:raise ValueError('速度范围为1～10米/秒。')
                world.speed = speed
            elif self.path == '/api/qwen/start':
                if not self.server.agent.health():raise ValueError(self.server.agent.label+' 尚未连接，未启动模型测试。')
                generation = world.start(body.get('target'),'qwen')
                self.server.model_inputs=[]
                Thread(target=run_agent,args=(self.server,generation),daemon=True).start()
            else:
                self.reply(404,{'error':'接口不存在。'});return
            self.reply(200,world.snapshot())
        except (ValueError,KeyError,TypeError) as error:
            self.reply(400,{'error':str(error)})

    def log_message(self, format, *args):
        if args and not str(args[0]).startswith(('GET /api/state','GET /api/health')):
            super().log_message(format,*args)


def run_agent(server, generation):
    world = server.world
    last_progress, stalled = None, 0
    for index in range(60):
        while True:
            state = world.snapshot()
            if state['generation'] != generation or state['phase'] != 'running':return
            if not state['motion'] and not state['hold']:break
            sleep(.1)
        observation = world.model_view()
        progress = (len(state['observed']), round(state['metrics']['distance_m'],1))
        stalled = stalled + 1 if progress == last_progress else 0
        last_progress = progress
        if stalled >= 3:
            with world.lock:
                if world.generation != generation:return
                world.phase='error';world.motion=None;world.finished_at=world.clock
                world.feedback='模型连续 3 轮没有移动或获得新车牌，任务已停止；目标仍是 '+world.goal+'。'
                world.event('model_stalled',message=world.feedback)
            return
        try:
            reply = server.agent.decide(observation)
            decision, seconds, payload = reply.decision, reply.seconds, reply.payload
            with world.lock:
                if world.generation != generation or world.phase!='running':return
                record = {'round':index+1,'decision':decision,'seconds':seconds,
                          'raw':reply.raw,'usage':reply.usage,'thinking_used':reply.thinking_used}
                world.decisions.append(record)
                server.model_inputs.append({'round':index+1,'payload':payload})
                try:world.command(decision['action'],decision['vehicle_id'],generation)
                except ValueError as error:
                    world.feedback = str(error)
                    record['error'] = str(error)
        except ModelDecisionError as error:
            with world.lock:
                if world.generation != generation:return
                world.decisions.append({'round':index+1,'decision':None,'seconds':error.seconds,
                                        'raw':error.raw,'error':str(error)})
                server.model_inputs.append({'round':index+1,'payload':error.payload})
                world.phase='error';world.motion=None;world.finished_at=world.clock
                world.feedback=str(error)
                world.event('model_error',message=str(error))
            return
        except (OSError,ValueError,KeyError,TypeError) as error:
            with world.lock:
                if world.generation != generation:return
                world.phase='error';world.motion=None
                world.finished_at=world.clock
                world.feedback='模型调用失败，任务已停止：'+str(error)
                world.event('model_error',message=str(error))
            return
    with world.lock:
        if world.generation == generation:
            world.phase='error';world.motion=None
            world.finished_at=world.clock
            world.feedback='超过 60 轮决策上限，未达到成功条件。'


def make_server(port=18130, model_url='http://127.0.0.1:18714', model_name='qwen3-1.7b-v9', model_label='Mac 本地 Qwen', model_thinking=None):
    server = ThreadingHTTPServer(('127.0.0.1',port),Handler)
    server.world = ParkingWorld()
    server.agent = QwenAgent(model_url,model_name,model_label,model_thinking)
    server.model_inputs=[]
    return server


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--port',type=int,default=18130)
    parser.add_argument('--model-config',type=Path,default=ROOT/'model-config.json')
    parser.add_argument('--model-url')
    parser.add_argument('--model-name')
    parser.add_argument('--model-label')
    args=parser.parse_args()
    config=json.loads(args.model_config.read_text()) if args.model_config.is_file() else {}
    server=make_server(args.port,args.model_url or config.get('url','http://127.0.0.1:18714'),
                       args.model_name or config.get('model','qwen3-1.7b-v9'),
                       args.model_label or config.get('label','Mac 本地 Qwen'),config.get('thinking'))
    def ticker():
        before=monotonic()
        while True:
            sleep(.05);now=monotonic()
            server.world.tick(min(.2,now-before));before=now
    Thread(target=ticker,daemon=True).start()
    print(f'停车场本地场景 http://127.0.0.1:{args.port}/',flush=True)
    server.serve_forever()


if __name__=='__main__':main()
