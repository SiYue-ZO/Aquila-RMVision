#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/rdk-host.sh"
DEST="${SP_RDK_SYSROOT:-$HOME/sysroots/rdk-x5}"
[[ "$DEST" == /* && "$DEST" != / && "$DEST" != "$HOME" ]] || { echo 'Invalid sysroot path' >&2; exit 2; }
mkdir -p "$DEST/usr/include" "$DEST/usr/lib" "$DEST/usr/hobot/lib" "$DEST/usr/share" "$DEST/lib"
# Invalid until the complete refresh succeeds; a partial sync cannot pass deployment gates.
rm -f "$DEST/abi.json"
TRANSPORT="ssh"
if [[ -n "${SP_SSH_CONTROL:-}" ]]; then
  [[ "$SP_SSH_CONTROL" =~ ^/[a-zA-Z0-9_./-]+$ ]] || exit 2
  TRANSPORT="ssh -S $SP_SSH_CONTROL"
fi
rsync -a --delete --no-owner --no-group -e "$TRANSPORT" "$RDK_HOST:/usr/include/" "$DEST/usr/include/"
rsync -a --delete --delete-excluded --no-owner --no-group --include='*/' --include='*.so*' --include='*.cmake' \
  --include='*.o' --include='libc_nonshared.a' --include='libpthread_nonshared.a' --exclude='*' \
  -e "$TRANSPORT" "$RDK_HOST:/usr/lib/aarch64-linux-gnu/" "$DEST/usr/lib/aarch64-linux-gnu/"
find "$DEST/usr/lib" -maxdepth 1 \( -type f -o -type l \) -name 'lib*.so*' -delete
rsync -a --no-owner --no-group --include='lib*.so*' --exclude='*/' --exclude='*' \
  -e "$TRANSPORT" "$RDK_HOST:/usr/lib/" "$DEST/usr/lib/"
rsync -a --delete --no-owner --no-group -e "$TRANSPORT" "$RDK_HOST:/usr/lib/cmake/" "$DEST/usr/lib/cmake/"
rsync -a --delete --no-owner --no-group -e "$TRANSPORT" "$RDK_HOST:/usr/hobot/lib/" "$DEST/usr/hobot/lib/"
rsync -a --delete --no-owner --no-group -e "$TRANSPORT" "$RDK_HOST:/usr/lib/hobot_spdev/" "$DEST/usr/lib/hobot_spdev/"
mkdir -p "$DEST/etc/alternatives"
rsync -a --delete --no-owner --no-group --include='lib*.so*' --exclude='*' \
  -e "$TRANSPORT" "$RDK_HOST:/etc/alternatives/" "$DEST/etc/alternatives/"
for directory in eigen3 cmake; do
  rsync -a --delete --no-owner --no-group -e "$TRANSPORT" "$RDK_HOST:/usr/share/$directory/" "$DEST/usr/share/$directory/"
done
[[ -e "$DEST/lib/aarch64-linux-gnu" ]] || ln -s ../usr/lib/aarch64-linux-gnu "$DEST/lib/aarch64-linux-gnu"
[[ -e "$DEST/lib/ld-linux-aarch64.so.1" ]] || ln -s aarch64-linux-gnu/ld-linux-aarch64.so.1 "$DEST/lib/ld-linux-aarch64.so.1"
python3 "$ROOT/scripts/sysroot-relativize-links.py" "$DEST"
ssh "${SSH_OPTS[@]}" "$RDK_HOST" 'python3 - <<'"'"'PY'"'"'
import pathlib, subprocess, re, json, datetime
stdlib=pathlib.Path("/usr/lib/aarch64-linux-gnu/libstdc++.so.6").resolve()
data=subprocess.check_output(["strings",str(stdlib)],text=True)
def latest(prefix):
    versions=re.findall(prefix+r"_([0-9.]+)",data)
    return max(versions,key=lambda x:tuple(map(int,x.split("."))))
print(json.dumps({"architecture":"aarch64","glibc":subprocess.check_output(["getconf","GNU_LIBC_VERSION"],text=True).split()[-1],"glibcxx":latest("GLIBCXX"),"cxxabi":latest("CXXABI"),"captured_utc":datetime.datetime.now(datetime.timezone.utc).isoformat()},indent=2))
PY' > "$DEST/abi.json"
mkdir -p "$ROOT/platform/rdk"
cp "$DEST/abi.json" "$ROOT/platform/rdk/sysroot.manifest"
echo "Sysroot synchronized to $DEST; ABI manifest recorded."
