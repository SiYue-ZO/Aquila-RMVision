#!/usr/bin/env python3
"""Deployment gate regressions; mutate only copied ELF/assets in temporary directories."""
from pathlib import Path
import hashlib
import json
import os
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BINARY = ROOT / 'build-rdk/standard_rdk'
GATE = ROOT / 'scripts/check-rdk-abi.py'


class AbiFailures(unittest.TestCase):
    def invoke(self, *args, env=None):
        return subprocess.run(['python3', str(GATE), *map(str, args)],
                              env={**os.environ, **(env or {})}, text=True, capture_output=True)

    def test_missing_manifest(self):
        result = self.invoke(env={'SP_RDK_MANIFEST': '/nonexistent/sp-abi-test.json'})
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertIn('manifest', result.stderr.lower())

    def test_missing_sysroot(self):
        result = self.invoke(env={'SP_RDK_SYSROOT': '/nonexistent/sp-sysroot-test'})
        self.assertNotEqual(result.returncode, 0, result.stdout)

    def test_not_elf(self):
        result = self.invoke(ROOT / 'README.md')
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertIn('Not an ELF', result.stderr)

    @unittest.skipUnless(BINARY.is_file() and shutil.which('patchelf'), 'requires cross build and patchelf')
    def test_modified_products_rejected(self):
        cases = {
            'missing_dependency': ['--add-needed', 'libsp_nonexistent_regression.so'],
            'absolute_rpath': ['--set-rpath', '/tmp/developer-only-regression'],
            'invalid_interpreter': ['--set-interpreter', '/no/such/loader'],
            'relative_rpath_outside_repo': ['--set-rpath', './developer-only-regression'],
        }
        with tempfile.TemporaryDirectory(prefix='sp-gate-elf-') as directory:
            for name, options in cases.items():
                with self.subTest(name=name):
                    target = Path(directory) / name
                    shutil.copy2(BINARY, target)
                    subprocess.run(['patchelf', *options, str(target)], check=True)
                    result = self.invoke(target)
                    self.assertNotEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_wrong_manifest_architecture(self):
        with tempfile.TemporaryDirectory(prefix='sp-gate-abi-') as directory:
            manifest = Path(directory) / 'abi.json'
            manifest.write_text(json.dumps({'architecture': 'x86_64', 'glibc': '2.35',
                                            'glibcxx': '3.4.30', 'cxxabi': '1.3.13'}))
            result = self.invoke(env={'SP_RDK_MANIFEST': str(manifest)})
            self.assertNotEqual(result.returncode, 0, result.stdout)


class AssetFailures(unittest.TestCase):
    def test_model_and_sdk_corruption_rejected(self):
        with tempfile.TemporaryDirectory(prefix='sp-gate-assets-') as directory:
            root = Path(directory)
            (root / 'scripts').mkdir()
            (root / 'assets').mkdir()
            sdk = root / 'third_party/hikrobot'
            (sdk / 'lib/arm64').mkdir(parents=True)
            shutil.copy2(ROOT / 'scripts/check-assets.py', root / 'scripts/check-assets.py')
            model = root / 'assets/model.bin'
            model.write_bytes(b'model-test-fixture')
            library = sdk / 'lib/arm64/libTest.so'
            library.write_bytes(b'sdk-test-fixture')
            digest = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
            (root / 'assets/manifest.json').write_text(json.dumps({'model': 'model.bin', 'sha256': digest(model)}))
            (sdk / 'manifest.json').write_text(json.dumps({'files': [
                {'file': 'lib/arm64/libTest.so', 'sha256': digest(library)}]}))
            command = ['python3', str(root / 'scripts/check-assets.py')]
            self.assertEqual(subprocess.run(command, capture_output=True).returncode, 0)
            for path in [model, library]:
                with self.subTest(path=path.name):
                    original = path.read_bytes()
                    path.write_bytes(b'corrupt-fixture')
                    self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)
                    path.write_bytes(original)


if __name__ == '__main__':
    unittest.main(verbosity=2)
