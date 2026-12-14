"""Tee child output into bounded workspace files and propagate termination."""
import argparse
from datetime import datetime, timezone
import logging
from logging.handlers import RotatingFileHandler
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('component', choices=('model','gateway','ros','mic3'))
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not command:
        parser.error('missing child command')
    directory = Path(os.environ.get('UAV_LOG_DIR', '/workspace/m400/logs/runtime'))
    logger = logging.getLogger(args.component)
    logger.setLevel(logging.INFO)
    try:
        directory.mkdir(parents=True, exist_ok=True)
        handler = RotatingFileHandler(directory / (args.component + '.log'), maxBytes=20*1024*1024,
                                     backupCount=4, encoding='utf-8')
    except OSError as error:
        print('UAV_SERVICE_LOG_UNAVAILABLE '+str(error),file=sys.stderr,flush=True)
        handler = logging.NullHandler()
    logger.addHandler(handler)
    env = dict(os.environ, PYTHONUNBUFFERED='1', UAV_COMPONENT=args.component)
    child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             start_new_session=True, env=env)
    stopping = threading.Event()

    def kill_later():
        if not stopping.wait(5) and child.poll() is None:
            try: os.killpg(child.pid, signal.SIGKILL)
            except ProcessLookupError: pass

    def terminate(signum, _):
        if child.poll() is None:
            try: os.killpg(child.pid, signum)
            except ProcessLookupError: pass
            threading.Thread(target=kill_later, daemon=True).start()

    signal.signal(signal.SIGTERM, terminate)
    signal.signal(signal.SIGINT, terminate)
    logger.info('%s service_start pid=%s', datetime.now(timezone.utc).isoformat(), child.pid)
    try:
        while True:
            raw = child.stdout.readline(65536)
            if not raw: break
            text = raw.decode('utf-8', errors='replace').rstrip('\n')
            logger.info('%s %s', datetime.now(timezone.utc).isoformat(timespec='milliseconds'), text)
            try:
                sys.stdout.buffer.write(raw)
                sys.stdout.buffer.flush()
            except (BrokenPipeError, OSError):
                pass
        code = child.wait()
        logger.info('%s service_exit code=%s', datetime.now(timezone.utc).isoformat(), code)
        return code if code >= 0 else 128-code
    finally:
        stopping.set()
        if child.poll() is None:
            terminate(signal.SIGTERM, None)
            try: child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()
        child.stdout.close()
        handler.close()


if __name__ == '__main__':
    sys.exit(main())
