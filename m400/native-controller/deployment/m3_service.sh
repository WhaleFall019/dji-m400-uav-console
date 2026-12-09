#!/bin/bash
PROG=/home/dji/m3_widget_gimbal_v2/build/m3_widget_gimbal
DIR=/open_app/m3_widget_gimbal_v2
LOG=$DIR/log/m3_widget_gimbal.log
PIDFILE=$DIR/run.pid

wait_usb() {
    for i in $(seq 1 30); do
        if lsusb 2>/dev/null | grep -qi "dji\|2ca3\|0bda.*dji"; then
            return 0
        fi
        # Also check if /dev/dji* exists
        if ls /dev/dji* 2>/dev/null | head -1 > /dev/null 2>&1; then
            return 0
        fi
        sleep 2
    done
    return 1
}

start() {
    exec 8>"$DIR/start.lock"
    flock -n 8 || return 0
    local previous_pid
    previous_pid="$(cat "$PIDFILE" 2>/dev/null)" || previous_pid=
    if [[ "$previous_pid" =~ ^[0-9]+$ ]] && [[ "$(readlink "/proc/$previous_pid/exe" 2>/dev/null)" == "$PROG" ]]; then
        echo "already running, pid=$previous_pid"
        return 0
    fi
    if [ ! -d "$DIR/widget_cfg" ] || [ ! -f "$DIR/cfg/m3_gimbal.cfg" ]; then
        echo "runtime resources missing under $DIR (need cfg/ and widget_cfg/)"
        return 1
    fi
    cd "$DIR" || return 1
    echo "waiting for drone USB..."
    wait_usb
    /usr/bin/python3 "$HOME/box/workspace/m4e-console/app/psdk_recovery.py" --prepare || return 1
    echo "starting m3_widget_gimbal..."
    M4E_ROS_BRIDGE_SOCKET="$HOME/box/workspace/m4e-console/state/control-ipc/psdk.sock" \
    M4E_ROS_BRIDGE_ALLOW_ROOT=1 \
    nohup "$PROG" cfg/m3_gimbal.cfg "$LOG" >> "$DIR/log/stdout.out" 2>&1 8>&- &
    echo $! > "$PIDFILE"
    echo "started, pid=$!"
}

stop() {
    if [ -f "$PIDFILE" ]; then
        PID=$(cat "$PIDFILE")
        kill -9 "$PID" 2>/dev/null && echo "stopped pid=$PID" || echo "pid $PID not found"
        rm -f "$PIDFILE"
    else
        pkill -9 -f "$PROG" 2>/dev/null && echo "stopped" || echo "not running"
    fi
}

case "$1" in
  start)   start ;;
  stop)    stop ;;
  restart) stop; sleep 3; start ;;
  status)
    if [ -f "$PIDFILE" ] && kill -0 "$(cat $PIDFILE)" 2>/dev/null; then
        echo "running, pid=$(cat $PIDFILE)"
    else
        echo "not running"
    fi
    ;;
  *) echo "Usage: $0 {start|stop|restart|status}" ;;
esac

