#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/rdk-host.sh"
RUN=0
WITH_CONFIGS=0
for argument in "$@"; do
  case "$argument" in
    --run) RUN=1 ;;
    --with-configs) WITH_CONFIGS=1 ;;
    standard_rdk) : ;; # Compatibility with the former single-target deployment command.
    *) echo "Unknown deployment option: $argument" >&2; exit 2 ;;
  esac
done
"$ROOT/scripts/check-rdk-abi.sh"
python3 "$ROOT/scripts/check-assets.py"
TRANSPORT=ssh
if [[ -n "${SP_SSH_CONTROL:-}" ]]; then TRANSPORT="ssh -S $SP_SSH_CONTROL"; fi
ssh "${SSH_OPTS[@]}" "$RDK_HOST" "mkdir -p '$RDK_PROJECT_DIR/build' '$RDK_PROJECT_DIR/configs'"
# No --delete: board recordings and field configuration are preserved.
rsync -a -e "$TRANSPORT" "$ROOT/third_party" "$ROOT/assets" "$ROOT/scripts" "$ROOT/docs" \
  "$ROOT/README.md" "$ROOT/use.md" "$RDK_HOST:$RDK_PROJECT_DIR/"
for binary in standard_rdk camera_probe bpu_check capture calibrate_camera calibrate_handeye; do
  rsync -a -e "$TRANSPORT" "$ROOT/build-rdk/$binary" "$RDK_HOST:$RDK_PROJECT_DIR/build/"
done
if [[ $WITH_CONFIGS -eq 1 ]]; then
  rsync -a -e "$TRANSPORT" "$ROOT/configs/" "$RDK_HOST:$RDK_PROJECT_DIR/configs/"
else
  rsync -a --ignore-existing -e "$TRANSPORT" "$ROOT/configs/" "$RDK_HOST:$RDK_PROJECT_DIR/configs/"
fi
echo "Deployed to $RDK_HOST:$RDK_PROJECT_DIR (field configs protected)."
if [[ $RUN -eq 1 ]]; then
  ssh "${SSH_OPTS[@]}" "$RDK_HOST" "python3 - '$RDK_PROJECT_DIR/build/standard_rdk' <<'PY'
import pathlib,sys
target=pathlib.Path(sys.argv[1]).resolve()
for proc in pathlib.Path('/proc').glob('[0-9]*'):
    try:
        exe=(proc/'exe').readlink()
        if str(exe).removesuffix(' (deleted)') == str(target):
            raise SystemExit('Already running PID '+proc.name+'; stop that managed instance before --run')
    except (FileNotFoundError,PermissionError,ProcessLookupError):
        pass
PY"
  exec ssh -t "${SSH_OPTS[@]}" "$RDK_HOST" "cd '$RDK_PROJECT_DIR' && exec ./scripts/run.sh"
fi
