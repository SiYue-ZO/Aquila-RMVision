#!/usr/bin/env python3
"""Validate deployment ELF files and their system dependency closure against the board sysroot."""
from __future__ import annotations
import json
import os
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
SYSROOT = Path(os.environ.get('SP_RDK_SYSROOT', str(Path.home() / 'sysroots/rdk-x5'))).resolve()
MANIFEST = Path(os.environ.get('SP_RDK_MANIFEST', str(SYSROOT / 'abi.json')))
VENDOR = ROOT / 'third_party/hikrobot/lib/arm64'
PRODUCTS = ['standard_rdk', 'camera_probe', 'bpu_check', 'capture', 'calibrate_camera', 'calibrate_handeye']

def output(*args: str) -> str:
    return subprocess.check_output(args, text=True, stderr=subprocess.STDOUT)

def version(value: str) -> tuple[int, ...]:
    return tuple(map(int, value.split('.')))

def main() -> int:
    if not (SYSROOT / 'usr/include/dnn/hb_dnn.h').is_file() or not MANIFEST.is_file():
        raise RuntimeError('Missing sysroot or ABI manifest: run scripts/sync-sysroot.sh')
    board = json.loads(MANIFEST.read_text())
    for key in ['glibc', 'glibcxx', 'cxxabi']:
        version(board[key])
    if board.get('architecture') != 'aarch64':
        raise RuntimeError('ABI manifest is not for aarch64')
    products = [Path(p).resolve() for p in sys.argv[1:]] if len(sys.argv) > 1 else [ROOT/'build-rdk'/p for p in PRODUCTS]
    applications = {p.resolve() for p in products}
    products += list(VENDOR.glob('*.so*'))
    directories = [VENDOR, SYSROOT/'usr/lib/aarch64-linux-gnu', SYSROOT/'usr/lib',
                   SYSROOT/'usr/hobot/lib', SYSROOT/'usr/lib/hobot_spdev', SYSROOT/'lib/aarch64-linux-gnu']
    # A few Ubuntu BLAS/LAPACK packages live in subdirectories behind alternatives.
    for base in list(directories[1:]):
        if base.is_dir():
            directories += [p for p in base.iterdir() if p.is_dir() and p.name in {'blas','lapack','atlas','pulseaudio'}]
    seen: set[Path] = set()
    queue = list(products)
    relative_vendor_rpaths: set[str] = set()
    while queue:
        file = queue.pop().resolve()
        if file in seen:
            continue
        if not file.is_file():
            raise RuntimeError(f'Missing ELF/dependency: {file}')
        with file.open('rb') as stream:
            magic = stream.read(4)
        if magic != b'\x7fELF':
            raise RuntimeError(f'Not an ELF file: {file}')
        seen.add(file)
        if 'AArch64' not in output('readelf', '-h', str(file)):
            raise RuntimeError(f'Wrong architecture: {file}')
        if file in applications:
            interpreter = re.search(r'Requesting program interpreter:\s*(.*?)\]',
                                    output('readelf','-lW',str(file)))
            if not interpreter or interpreter.group(1) != '/lib/ld-linux-aarch64.so.1':
                raise RuntimeError(f'Unexpected or missing program interpreter: {file}')
            loader = SYSROOT / interpreter.group(1).lstrip('/')
            if not loader.is_file():
                raise RuntimeError(f'Target dynamic loader missing from sysroot: {loader}')
            queue.append(loader)
        dynamic = output('readelf', '-dW', str(file))
        for paths in re.findall(r'(?:RPATH|RUNPATH).*?\[(.*?)\]', dynamic):
            for entry in paths.split(':'):
                if entry.startswith('/'):
                    raise RuntimeError(f'Absolute runtime search path in {file}: {entry}')
                if file in applications and not (entry == '$ORIGIN' or entry.startswith('$ORIGIN/')):
                    raise RuntimeError(f'Application RPATH must use $ORIGIN: {file}: {entry}')
                if file.is_relative_to(VENDOR) and not entry.startswith('$ORIGIN'):
                    relative_vendor_rpaths.add(entry)
        versions = output('readelf', '--version-info', '--wide', str(file))
        for prefix, key in [('GLIBC','glibc'),('GLIBCXX','glibcxx'),('CXXABI','cxxabi')]:
            needs = re.findall(r'\b'+prefix+r'_([0-9]+(?:\.[0-9]+)+)\b', versions)
            if needs and version(max(needs,key=version)) > version(board[key]):
                raise RuntimeError(f'{file.name}: {prefix} needs {max(needs,key=version)}, board {board[key]}')
        for name in re.findall(r'\(NEEDED\).*?\[(.*?)\]', dynamic):
            dependency = next((d/name for d in directories if (d/name).is_file()), None)
            if dependency is None:
                # resolve symlinks whose alternatives directory was not part of the minimal sysroot
                candidates = list((SYSROOT/'usr/lib/aarch64-linux-gnu').glob('*/'+name))
                dependency = next((p for p in candidates if p.is_file()), None)
            if dependency is None:
                raise RuntimeError(f'{file.name}: missing DT_NEEDED {name}')
            queue.append(dependency)
    print(f'[PASS] {len(products)} deployment ELF entries; {len(seen)} ELF dependency closure files; aarch64 / ABI / dependencies / RPATH')
    if relative_vendor_rpaths:
        print('[INFO] Unmodified MVS SDK has relative vendor RPATH entries; run.sh supplies its scoped LD_LIBRARY_PATH:', sorted(relative_vendor_rpaths))
    print('[INFO] MVS dlopen/USB behavior additionally requires camera_probe on the actual X5.')
    return 0

if __name__ == '__main__':
    try:
        sys.exit(main())
    except (RuntimeError, ValueError, OSError, subprocess.CalledProcessError) as error:
        print('[FAIL]', error, file=sys.stderr)
        sys.exit(1)
