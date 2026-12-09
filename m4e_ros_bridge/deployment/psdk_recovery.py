"""Recover the local PSDK endpoint used by the web and DJI radio consoles."""

import argparse
import errno
import fcntl
import os
from pathlib import Path
import socket
import stat
import subprocess


PROJECT = Path.home() / "box" / "workspace" / "m4e-console"
IPC = PROJECT / "state" / "control-ipc"
PSDK_SOCKET = IPC / "psdk.sock"
REQUEST = IPC / "psdk-start.request"
SERVICE = Path("/open_app/m3_widget_gimbal_v2/m3_service.sh")
PROGRAM = Path.home() / "m3_widget_gimbal_v2" / "build" / "m3_widget_gimbal"


def prepare_socket(path):
    try:
        before = path.lstat()
    except FileNotFoundError:
        return
    if not stat.S_ISSOCK(before.st_mode) or before.st_uid != os.geteuid():
        raise RuntimeError(f"PSDK 接口路径被其他文件占用 {path}")
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as probe:
        probe.settimeout(1)
        try:
            probe.connect(str(path))
        except OSError as error:
            if error.errno != errno.ECONNREFUSED:
                raise
        else:
            raise RuntimeError("PSDK 接口已经有进程在监听。")
    after = path.lstat()
    if (after.st_dev, after.st_ino) != (before.st_dev, before.st_ino):
        raise RuntimeError("PSDK 接口正在更新。")
    path.unlink()


def process_running():
    for entry in Path("/proc").iterdir():
        if not entry.name.isdecimal():
            continue
        try:
            executable = os.readlink(entry / "exe")
        except OSError:
            continue
        if executable in (str(PROGRAM), str(PROGRAM) + " (deleted)"):
            return True
    return False


def listener_ready():
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as probe:
        probe.settimeout(1)
        try:
            probe.connect(str(PSDK_SOCKET))
        except (FileNotFoundError, ConnectionRefusedError, socket.timeout):
            return False
    return True


def recover(autostart=False):
    if not autostart and not REQUEST.exists():
        return
    with (IPC / "psdk-recovery.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return
        if not autostart and not REQUEST.exists():
            return
        if listener_ready():
            REQUEST.unlink(missing_ok=True)
        elif not process_running():
            subprocess.run([str(SERVICE), "start"], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--prepare", action="store_true", help="清理确认失效的本地接口后启动 PSDK")
    mode.add_argument("--autostart", action="store_true", help="定期检查 PSDK，供妙算无需打开网页时自行恢复")
    args = parser.parse_args()
    try:
        if args.prepare:
            IPC.mkdir(parents=True, exist_ok=True)
            prepare_socket(PSDK_SOCKET)
        else:
            recover(autostart=args.autostart)
    except (OSError, RuntimeError, subprocess.CalledProcessError) as error:
        parser.exit(1, str(error) + "\n")


if __name__ == "__main__":
    main()
