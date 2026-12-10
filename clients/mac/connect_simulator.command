#!/bin/zsh
set -eu
project_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
if ! launchctl list com.dji.m400.assistant-simulator >/dev/null 2>&1 || ! launchctl list com.dji.m400.manifold-tunnel >/dev/null 2>&1; then
  /usr/bin/python3 "$project_dir/install_simulator_services.py"
fi
ssh_socket="$HOME/.ssh/manifold3-192.168.77.2.sock"
if ! ssh -S "$ssh_socket" -O check dji@192.168.77.2 >/dev/null 2>&1; then
  ssh -MNf -S "$ssh_socket" -o ControlPersist=8h -o ServerAliveInterval=15 -o ServerAliveCountMax=3 dji@192.168.77.2
fi
printf '仿真状态桥接与 SSH 自动恢复服务已就绪。\n打开 Assistant 2、连接 M400 并启动仿真后，控制台会自动读取状态。\n'
