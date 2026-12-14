#!/bin/bash
set -euo pipefail
export PATH=/usr/local/bin:/usr/bin:/bin
workspace="$(cd -- "$(dirname -- "$0")" && pwd)"
container=m400-console
image=m4e-runtime:22.04-cuda11.4-r2
automatic=false
case "${1-}" in
    --reconcile) automatic=true ;;
    "") ;;
    *) printf 'Usage: %s [--reconcile]\n' "$0" >&2; exit 2 ;;
esac

mkdir -p "$workspace/logs"
exec 9>"$workspace/logs/mic3-rebind.lock"
flock -n 9 || exit 0

usb_device=
for entry in /sys/bus/usb/devices/*; do
    if [[ -r "$entry/idVendor" && -r "$entry/idProduct" ]] &&
        [[ $(<"$entry/idVendor") == 2ca3 &&
           ( $(<"$entry/idProduct") == 4015 || $(<"$entry/idProduct") == 4115 ) ]]; then
        printf -v candidate '/dev/bus/usb/%03d/%03d' "$(<"$entry/busnum")" "$(<"$entry/devnum")"
        if [[ -c "$candidate" ]]; then usb_device=$candidate; break; fi
    fi
done

start_new() {
    local node=$1
    local options=(--name "$container" --network host --gpus all)
    local command=(/bin/bash /workspace/m400/app/deployment/launch.sh)
    if [[ -n "$node" ]]; then
        options+=(--device "$node")
        command+=("$node")
    fi
    box-run "${options[@]}" "$image" -- "${command[@]}"
}

if ! status=$(box-inspect -f '{{.State.Status}}' "$container" 2>/dev/null); then
    if ! "$automatic"; then start_new "$usb_device"; fi
    exit 0
fi
bound=$(box-inspect -f '{{range .HostConfig.Devices}}{{println .PathOnHost}}{{end}}' "$container")
if [[ "$status" == restarting ]]; then exit 0; fi
if [[ "$status" == running && ( "$bound" == "$usb_device" || -z "$usb_device" ) ]]; then exit 0; fi
if [[ "$status" != running ]]; then
    if "$automatic"; then
        error=$(box-inspect -f '{{.State.Error}}' "$container")
        [[ -n "$bound" && "$error" == *"error gathering device information"* ]] || exit 0
    fi
    if [[ "$bound" == "$usb_device" ]]; then box-start "$container"; exit 0; fi
fi

if [[ "$(box-inspect -f '{{.Config.Image}}' "$container")" != "$image" ]] ||
   [[ "$(box-inspect -f '{{index .Config.Cmd 1}}' "$container")" != /workspace/m400/app/deployment/launch.sh ]] ||
   [[ -n "$bound" && "$bound" != /dev/bus/usb/* ]]; then
    printf '%s\n' 'M400 容器配置与项目启动方式不匹配。' >&2
    exit 1
fi

if [[ "$status" == running ]]; then
    if ! python3 - <<'PY'
import json
from urllib.request import urlopen

try:
    with urlopen("http://127.0.0.1:18104/api/m4e/status", timeout=5) as response:
        state = json.load(response)
except (OSError, ValueError):
    raise SystemExit(1)
queue = state.get("bench_queue", {})
flight_state = state.get("flight_state")
bridge_unavailable = (flight_state == "unknown" and state.get("reason") == "bridge_unavailable"
                      and state.get("ready") is False and state.get("bench_ready") is False)
if (not (flight_state == "ground" or bridge_unavailable)
        or state.get("bench_state") in {"queued", "starting", "running", "timing", "stopping"}
        or queue.get("current", True) is not None or queue.get("pending") != []):
    raise SystemExit(1)
PY
    then
        if ! "$automatic"; then printf '%s\n' '等待飞控确认地面空闲后绑定 Mic 3。'; fi
        exit 0
    fi
    box-stop "$container"
fi
backup="$container-mic3-$(date +%s)-$$"
if ! box-rename "$container" "$backup"; then
    box-start "$container" || true
    exit 1
fi
if ! start_new "$usb_device"; then
    if box-inspect "$container" >/dev/null 2>&1; then box-rm "$container" || true; fi
    box-rename "$backup" "$container"
    box-start "$container" || true
    exit 1
fi

# The replacement must run the same web and model services before discarding
# this stopped instance. Project files and model assets are workspace mounts.
for attempt in {1..20}; do
    if wget -q -T 2 -O- http://127.0.0.1:18104/health | grep -q '"model": "ready"'; then
        if /usr/bin/python3 "$workspace/app/diagnostics/archive_container.py" "$backup" \
            --dir "$workspace/logs/runtime/archives" --reason mic3_rebind --new-device="${usb_device:-none}"; then
            box-rm "$backup"
        else
            printf 'Log archive failed; retained stopped container %s.\n' "$backup" >&2
            exit 1
        fi
        printf 'Mic 3 USB mapping: %s\n' "${usb_device:-none}"
        exit 0
    fi
    sleep 1
done
printf 'M400 replacement still loading; retained %s for rollback.\n' "$backup" >&2
