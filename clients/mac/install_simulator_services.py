#!/usr/bin/env python3
"""Install the per-user status bridge and automatic SSH-forward recovery."""
import os,plistlib,shutil,subprocess
from pathlib import Path

root=Path(__file__).resolve().parent
node=shutil.which('node') or '/Applications/ChatGPT.app/Contents/Resources/node'
assert Path(node).is_file(),'Node runtime was not found'
agents=Path.home()/'Library/LaunchAgents';agents.mkdir(parents=True,exist_ok=True)
logs=Path.home()/'Library/Logs/manifold-uav-console';logs.mkdir(parents=True,exist_ok=True,mode=0o700)
domain='gui/'+str(os.getuid())
for label,script in [('com.dji.m400.assistant-simulator','assistant_simulator.mjs'),('com.dji.m400.manifold-tunnel','assistant_tunnel.mjs')]:
 data={'Label':label,'ProgramArguments':[node,str(root/script)],'RunAtLoad':True,'KeepAlive':True,'ThrottleInterval':5,
       'ProcessType':'Background','StandardOutPath':str(logs/(label+'.log')),'StandardErrorPath':str(logs/(label+'.error.log'))}
 file=agents/(label+'.plist');file.write_bytes(plistlib.dumps(data));file.chmod(0o600)
 subprocess.run(['launchctl','bootout',domain+'/'+label],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
 subprocess.run(['launchctl','remove',label],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
 subprocess.run(['launchctl','bootstrap',domain,str(file)],check=True)
print('Mac 仿真状态桥接与 SSH 自动恢复服务已安装。')
