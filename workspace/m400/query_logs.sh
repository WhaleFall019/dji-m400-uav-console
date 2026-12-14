#!/bin/bash
set -euo pipefail
workspace="$(cd -- "$(dirname -- "$0")" && pwd)"
export PYTHONPATH="$workspace/app${PYTHONPATH:+:$PYTHONPATH}"
export UAV_LOG_DIR="$workspace/logs/runtime"
exec /usr/bin/python3 -m diagnostics.report "$@"
