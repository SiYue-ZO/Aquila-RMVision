#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
ARGS=()
if [[ "${1:-}" == --reconfigure ]]; then ARGS+=(--fresh); shift; fi
cmake "${ARGS[@]}" --preset rdk-x5
if command -v ccache >/dev/null; then
  cmake --preset rdk-x5 -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache
fi
if [[ $# -gt 0 ]]; then
  cmake --build build-rdk -j "${SP_JOBS:-8}" --target "$@"
else
  cmake --build build-rdk -j "${SP_JOBS:-8}"
fi
if [[ $# -gt 0 ]]; then
  for target in "$@"; do "$ROOT/scripts/check-rdk-abi.sh" "$ROOT/build-rdk/$target"; done
else
  "$ROOT/scripts/check-rdk-abi.sh"
fi
