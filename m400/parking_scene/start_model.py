"""Connect the parking scene to its configured device through SSH."""
import argparse
import json
from pathlib import Path
import subprocess
from time import monotonic, sleep
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parent


def main(default_config=ROOT/'model-config.json'):
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path, default=default_config)
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    socket = str(Path(config['control_path']).expanduser())
    target = config['ssh_user']+'@'+config['ssh_host']
    ssh = ['ssh', '-S', socket, '-o', 'HostKeyAlias='+config['host_key_alias'], target]
    connected = subprocess.run(ssh[:-1]+['-O', 'check', target], capture_output=True).returncode == 0
    if not connected:
        subprocess.run(ssh[:-1]+['-M', '-fN', '-o', 'ControlPersist=8h',
            '-o', 'ServerAliveInterval=30', '-o', 'ServerAliveCountMax=3',
            '-o', 'ConnectTimeout=8', target], check=True)
    try:
        with urlopen(config['url']+'/v1/models', timeout=2) as response:
            models = json.load(response)['data']
    except OSError:
        models = None
    if models is not None:
        if not any(model.get('id') == config['model'] for model in models):
            raise RuntimeError('本地转发端口已被其他模型占用。')
    else:
        forwarding = f"127.0.0.1:{config['local_port']}:127.0.0.1:{config['remote_port']}"
        subprocess.run(ssh[:-1]+['-O', 'forward', '-L', forwarding, target], check=True)
    deadline = monotonic()+60
    while monotonic() < deadline:
        try:
            with urlopen(config['url']+'/v1/models', timeout=2) as response:
                models = json.load(response)['data']
            if any(model.get('id') == config['model'] for model in models):
                print(config['label']+' 已连接：'+config['url'])
                return
        except OSError:
            pass
        sleep(.5)
    raise RuntimeError(config['label']+' 尚未就绪，请检查设备上的模型服务。')


if __name__ == '__main__':
    main()
