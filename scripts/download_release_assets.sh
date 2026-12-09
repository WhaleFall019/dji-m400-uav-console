#!/usr/bin/env bash
set -euo pipefail
project="$(cd -- "$(dirname -- "$0")/.." && pwd)"
mkdir -p "$project/dist"
gh release download v2026.12.09 --repo WhaleFall019/dji-m400-uav-console --dir "$project/dist" \
  --pattern qwen3-1.7b-v9-q8_0.gguf \
  --pattern paraformer-int8-models-20261209.tar.gz \
  --pattern M400UavConsole-0.6.3-json.apk \
  --pattern m3_widget_gimbal-aarch64-psdk3.17.0 \
  --pattern SHA256SUMS
cd "$project/dist"
if command -v sha256sum >/dev/null 2>&1; then
  sha256sum -c SHA256SUMS
else
  shasum -a 256 -c SHA256SUMS
fi
