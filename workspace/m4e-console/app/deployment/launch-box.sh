#!/bin/bash
set -euo pipefail

workspace=/workspace/m4e-console
app=/app
export M4E_MIC3_USB_DEVICE="${1-}"
export M4E_ROS2_PREFIX="$workspace/runtime/ros/humble"
export ROS_LOCALHOST_ONLY=1
export PYTHONDONTWRITEBYTECODE=1
export CUDA_CACHE_PATH="$workspace/state/cuda-cache"
export CUDA_CACHE_MAXSIZE=1073741824
export LD_LIBRARY_PATH="$app/llama:$workspace/runtime/cuda-11.4:/usr/lib/aarch64-linux-gnu/tegra"

pids=()
cleanup() {
    if (("${#pids[@]}")); then
        kill "${pids[@]}" 2>/dev/null || true
        wait "${pids[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 0' TERM INT

cd "$app"
"$app/llama/llama-server" -m "$app/model.gguf" --alias qwen3-1.7b-v9 \
    --host 127.0.0.1 --port 18713 -c 1536 -ngl 99 --parallel 1 --no-warmup --reasoning off -t 4 &
pids+=("$!")

"$app/deployment/ros2-python" -m ros_bridge.ros2_bridge --socket "$app/control-ipc/psdk.sock" &
pids+=("$!")

/usr/bin/python3 -m console.gateway &
pids+=("$!")

wait -n "${pids[@]}"
exit 1
