#!/usr/bin/env python3
"""Validate shipped model and the exact MVS SDK file set before deployment."""
from pathlib import Path
import hashlib
import json

ROOT = Path(__file__).resolve().parents[1]
model = json.loads((ROOT/'assets/manifest.json').read_text())
checks = [(ROOT/'assets'/model['model'], model['sha256'])]
sdk = json.loads((ROOT/'third_party/hikrobot/manifest.json').read_text())
checks += [(ROOT/'third_party/hikrobot'/entry['file'],entry['sha256']) for entry in sdk['files']]
expected_sdk = {entry['file'] for entry in sdk['files']}
sdk_root = ROOT/'third_party/hikrobot'
actual_sdk = {p.relative_to(sdk_root).as_posix() for folder in ['include','lib']
              for p in (sdk_root/folder).rglob('*') if p.is_file()}
if actual_sdk != expected_sdk:
    raise SystemExit(f'SDK file set mismatch: extra={actual_sdk-expected_sdk}, missing={expected_sdk-actual_sdk}')
for path, expected in checks:
    actual = hashlib.sha256(path.read_bytes()).hexdigest()
    if actual != expected:
        raise SystemExit(f'Asset hash mismatch: {path}')
print(f'[PASS] model and {len(sdk["files"])} SDK assets match SHA256 manifests')
