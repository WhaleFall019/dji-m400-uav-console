#!/bin/bash
set -euo pipefail

export PATH="/usr/local/bin:/usr/bin:/bin:$PATH"
container=m4e-console
image=m4e-runtime:22.04-cuda11.4-r2
state_dir="$HOME/box/workspace/m4e-console/state"
rebuild_pending="$state_dir/mic3-rebind-pending"
automatic=false
if [[ ${1-} == --reconcile ]]; then
    automatic=true
elif [[ $# != 0 ]]; then
    printf '%s\n' 'Usage: start-box.sh [--reconcile]' >&2
    exit 2
fi

mkdir -p "$state_dir"
exec 9>"$state_dir/mic3-bind.lock"
flock -n 9 || exit 0

mic_device=
for entry in /sys/bus/usb/devices/*; do
    if [[ -r "$entry/idVendor" && -r "$entry/idProduct" ]] &&
        [[ $(<"$entry/idVendor") == 2ca3 &&
           ( $(<"$entry/idProduct") == 4015 || $(<"$entry/idProduct") == 4115 ) ]]; then
        printf -v candidate '/dev/bus/usb/%03d/%03d' "$(<"$entry/busnum")" "$(<"$entry/devnum")"
        if [[ -c "$candidate" ]]; then
            mic_device="$candidate"
            break
        fi
    fi
done

start_new() {
    local options=(--name "$container" --network host --gpus all)
    if [[ -n "$mic_device" ]]; then options+=(--device "$mic_device"); fi
    box-run "${options[@]}" "$image" -- /bin/bash /workspace/m4e-console/app/deployment/launch-box.sh "$mic_device"
    rm -f "$rebuild_pending"
}

containers="$(box-ps -a)"
if ! status="$(box-inspect -f '{{.State.Status}}' "$container" 2>/dev/null)"; then
    if awk -v name="$container" 'NR > 1 && $NF == name { found=1 } END { exit !found }' <<<"$containers"; then
        printf '%s\n' '无法读取现有容器状态。' >&2
        exit 1
    fi
    if ! "$automatic" || [[ -e "$rebuild_pending" ]]; then start_new; fi
    exit 0
fi

bound="$(box-inspect -f '{{range .HostConfig.Devices}}{{println .PathOnHost}}{{end}}' "$container")"
if [[ "$status" == running && ( "$bound" == "$mic_device" || -z "$mic_device" ) ]]; then exit 0; fi
if [[ "$status" == restarting ]]; then exit 0; fi
if [[ "$status" != running ]]; then
    if "$automatic"; then
        reason="$(box-inspect -f '{{.State.Error}}' "$container")"
        [[ "$reason" == *"error gathering device information"* && "$bound" == /dev/bus/usb/* ]] || exit 0
    fi
    if [[ "$bound" == "$mic_device" ]]; then box-start "$container"; exit 0; fi
fi

if [[ "$(box-inspect -f '{{.Config.Image}}' "$container")" != "$image" ]] ||
    [[ -n "$bound" && "$bound" != /dev/bus/usb/* ]]; then
    printf '%s\n' '容器配置与项目启动方式不匹配。' >&2
    exit 1
fi

if [[ "$status" == running ]]; then
    # Retain the live action queue while the aircraft is busy or telemetry is unavailable.
    if ! python3 - <<'PY'
import json
from urllib.request import urlopen

try:
    with urlopen("http://127.0.0.1:18092/api/m4e/status", timeout=6) as response:
        status = json.load(response)
except OSError:
    raise SystemExit(1)
queue = status.get("bench_queue", {})
active = {"queued", "starting", "timing", "running", "stopping"}
if ("bench_queue" not in status or status.get("flight_state") != "ground"
        or status.get("bench_state") in active or queue.get("current") or queue.get("pending")):
    raise SystemExit(1)
PY
    then
        if ! "$automatic"; then printf '%s\n' '等待飞控确认地面空闲，随后可重新绑定 Mic 3。' >&2; fi
        exit 0
    fi
fi

id="$(box-inspect -f '{{.Id}}' "$container")"
backup="m4e-recovery:mic3-${id:0:12}"
if ! box-inspect "$backup" >/dev/null 2>&1; then box-commit "$container" "$backup"; fi
touch "$rebuild_pending"
if [[ "$status" == running ]]; then box-stop "$container"; fi
box-rm "$container"
start_new
