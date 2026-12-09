"""Start the configured existing Mac Qwen model on loopback with Metal."""
from pathlib import Path
import argparse
import json
import subprocess
import time
from urllib.request import urlopen
from agent import THINKING_ENABLED, THINKING_BUDGET

ROOT=Path(__file__).resolve().parent


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--config',type=Path,default=ROOT/'.local-model.json')
    args=parser.parse_args()
    config=json.loads(args.config.read_text())
    port=config.get('port',18714)
    if type(port) is not int or not 1024<=port<=65535:raise ValueError('模型端口无效。')
    url=f'http://127.0.0.1:{port}'
    try:
        with urlopen(url+'/v1/models',timeout=2) as r:models=json.load(r)['data']
    except OSError:
        models=None
    if models is not None:
        if not any(m.get('id')==config['alias'] for m in models):
            raise RuntimeError('该端口已运行其他模型，未替换现有服务。')
        print('本地 Qwen 已运行：'+url);return
    model=Path(config['model_path']).expanduser()
    if not model.is_file():raise FileNotFoundError('配置的本地模型文件不存在。')
    log=open('/tmp/m400-parking-qwen.log','a')
    process=subprocess.Popen([config.get('llama_server','/opt/homebrew/bin/llama-server'),
        '-m',str(model),'--host','127.0.0.1','--port',str(port),'--alias',config['alias'],
        '-c','4096','-ngl','99','--parallel','1',
        '--reasoning','on' if THINKING_ENABLED else 'off',
        '--reasoning-format','deepseek','--reasoning-budget',str(THINKING_BUDGET),
        '--chat-template-kwargs',json.dumps({'enable_thinking':THINKING_ENABLED}),
        '-t','4','--no-webui'],
        stdout=log,stderr=log,start_new_session=True)
    (ROOT/'reports').mkdir(exist_ok=True)
    (ROOT/'reports/qwen.pid').write_text(str(process.pid))
    deadline=time.monotonic()+60
    while time.monotonic()<deadline and process.poll() is None:
        try:
            with urlopen(url+'/health',timeout=1) as r:
                if r.status==200:print('本地 Qwen 已就绪：'+url);return
        except OSError:pass
        time.sleep(.2)
    raise RuntimeError('模型尚未就绪，请查看 /tmp/m400-parking-qwen.log。')


if __name__=='__main__':main()
