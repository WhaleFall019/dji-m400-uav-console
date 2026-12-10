#!/bin/bash
set -euo pipefail
base="$HOME/manifold-jammy"
exec /usr/bin/bwrap --unshare-user --uid 0 --gid 0 --unshare-pid --unshare-ipc --unshare-uts \
  --die-with-parent --ro-bind "$base/rootfs" / --proc /proc --dev /dev \
  --bind /dev/shm /dev/shm --tmpfs /tmp --ro-bind "$base/app" /app \
  --setenv HOME /tmp --chdir /app \
  /app/ros2-python /app/ros2_bridge.py --socket /app/control-ipc/psdk.sock
