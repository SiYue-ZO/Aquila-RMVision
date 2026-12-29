#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export LD_LIBRARY_PATH="$ROOT/third_party/hikrobot/lib/arm64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$ROOT/build/standard_rdk" "$@"
