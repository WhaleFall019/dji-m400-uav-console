#!/bin/bash
set -euo pipefail
pids=()
cleanup() {
  if (("${#pids[@]}")); then kill "${pids[@]}" 2>/dev/null || true; fi
}
trap cleanup EXIT
trap 'exit 0' TERM INT
printf 'Container userspace: '
grep '^PRETTY_NAME=' /etc/os-release
uname -m
/app/llama/llama-server -m /app/model.gguf --alias qwen3-1.7b-v9 --host 127.0.0.1 --port 18713 \
  -c 1536 -ngl "${MANIFOLD_GPU_LAYERS:-0}" --parallel 1 --no-warmup --reasoning off -t 4 &
pids+=("$!")
/usr/bin/python3 /app/gateway.py &
pids+=("$!")
wait -n "${pids[@]}"
