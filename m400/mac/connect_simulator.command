#!/bin/zsh
set -eu
project_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
node_runtime="$(command -v node || true)"
if [[ -z "$node_runtime" ]]; then
  node_runtime=/Applications/ChatGPT.app/Contents/Resources/node
fi
if ! launchctl list com.dji.m400.assistant-simulator >/dev/null 2>&1; then
  launchctl submit -l com.dji.m400.assistant-simulator \
    -o /tmp/m400-assistant-simulator.log -e /tmp/m400-assistant-simulator-error.log \
    -- "$node_runtime" "$project_dir/assistant_simulator.mjs"
fi
ssh_socket="$HOME/.ssh/manifold3-192.168.77.2.sock"
if ! ssh -S "$ssh_socket" -O check dji@192.168.77.2 >/dev/null 2>&1; then
  ssh -M -S "$ssh_socket" -o ControlPersist=8h -Nf dji@192.168.77.2
fi
if ! nc -z 127.0.0.1 18104 >/dev/null 2>&1; then
  ssh -S "$ssh_socket" -O forward -L 127.0.0.1:18104:127.0.0.1:18104 dji@192.168.77.2
fi
if ! ssh -S "$ssh_socket" dji@192.168.77.2 \
  'wget -q -t 1 -T 2 -O /dev/null http://127.0.0.1:18106/state'; then
  ssh -S "$ssh_socket" -O forward -R 127.0.0.1:18106:127.0.0.1:18106 dji@192.168.77.2
fi
printf 'M400 仿真连接已建立。\n请保持 Assistant 2 的 M400 仿真开启，并在网页选择「仿真模拟」。\nhttp://127.0.0.1:18104/m400#simulation\n'
