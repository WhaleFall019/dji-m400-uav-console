#!/bin/bash
set -euo pipefail
workspace=/workspace/m400
app="$workspace/app"
umask 007
export PYTHONUNBUFFERED=1 UAV_LOG_DIR="$workspace/logs/runtime"
mkdir -p "$UAV_LOG_DIR"
export M4E_MIC3_USB_DEVICE="${1-}"
export M4E_ROS2_PREFIX="$workspace/runtime/ros/humble"
export ROS_DOMAIN_ID=41 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
export CUDA_CACHE_PATH="$workspace/logs/cuda-cache-gpu" CUDA_CACHE_MAXSIZE=1073741824
export LD_LIBRARY_PATH="$app/llama:$workspace/runtime/cuda-11.4:/usr/lib/aarch64-linux-gnu/tegra"
pids=()
cleanup() {
    kill "${pids[@]}" 2>/dev/null || true
    wait "${pids[@]}" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 0' TERM INT
cd "$app"
/usr/bin/python3 -m diagnostics.service_log model -- "$app/llama/llama-server" -m "$app/model.gguf" --alias qwen3-1.7b-v9 \
    --host 127.0.0.1 --port 18714 -c 1536 -ngl 99 --fit off --parallel 1 --no-warmup --reasoning off -t 4 &
pids+=("$!")
/usr/bin/python3 -m diagnostics.service_log ros -- "$app/deployment/ros2-python" -m ros_bridge.ros2_bridge --socket "$app/control-ipc/psdk.sock" &
pids+=("$!")
/usr/bin/python3 -m diagnostics.service_log gateway -- /usr/bin/python3 -m console.gateway &
pids+=("$!")
wait -n "${pids[@]}"
exit 1
