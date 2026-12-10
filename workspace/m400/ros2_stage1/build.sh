#!/bin/bash
set -eo pipefail
project="$(cd -- "$(dirname -- "$0")" && pwd)"
staging="$project/../.stage1-build"
sdk="${PSDK_ROOT:-$staging/Payload-SDK-3.17.0}"
expected=274a5782632dd3bbbe4acd011196173a56db149f9e7b215041163051df84365d
library="$sdk/psdk_lib/lib/aarch64-linux-gnu-gcc/libpayloadsdk.a"
printf '%s  %s\n' "$expected" "$library" | sha256sum -c -
source /opt/ros/humble/setup.bash
cd "$project"
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon --log-base "$staging/build-log" build \
  --base-paths src --merge-install --executor sequential \
  --build-base "$staging/colcon-build" --install-base "$project/install" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release "-DPSDK_ROOT=$sdk"
