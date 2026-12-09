#!/bin/zsh
set -eu
scene_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
cd "$scene_dir"
if [[ -f "$scene_dir/model-config.json" ]]; then
  python3 start_model.py
elif [[ -f "$scene_dir/nx3-model.json" ]]; then
  python3 start_nx3_qwen.py
elif [[ -f "$scene_dir/.local-model.json" ]]; then
  python3 start_local_qwen.py || print '本地 Qwen 启动失败，场景仍可用于手动调试。'
fi
exec python3 server.py --port 18130 "$@"
