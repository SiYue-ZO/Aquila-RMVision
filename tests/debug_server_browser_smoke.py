#!/usr/bin/env python3
"""Real Chrome smoke for the lightweight preview; only Python's standard library is required.

Usage: python3 tests/debug_server_browser_smoke.py build/debug_server_fixture
The fixture is hardware-free; the browser profile and logs live in a temporary directory.
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import os
from pathlib import Path
import shutil
import socket
import struct
import subprocess
import tempfile
import time
import urllib.parse
import urllib.request


class WebSocket:
    def __init__(self, url: str):
        address = urllib.parse.urlsplit(url)
        self.sock = socket.create_connection((address.hostname, address.port), timeout=5)
        key = base64.b64encode(os.urandom(16)).decode()
        request = (
            f"GET {address.path} HTTP/1.1\r\nHost: {address.netloc}\r\n"
            f"Upgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
            "Sec-WebSocket-Version: 13\r\n\r\n"
        )
        self.sock.sendall(request.encode())
        response = bytearray()
        while not response.endswith(b"\r\n\r\n"):
            response.extend(self.sock.recv(1))
        expected = base64.b64encode(hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest())
        if not response.startswith(b"HTTP/1.1 101 ") or expected not in response:
            raise RuntimeError(f"Chrome WebSocket handshake failed: {response[:300]!r}")
        self.sequence = 0
        self.exceptions = []

    def _read(self, size: int) -> bytes:
        data = bytearray()
        while len(data) < size:
            chunk = self.sock.recv(size - len(data))
            if not chunk:
                raise RuntimeError("Chrome closed the debugger socket")
            data.extend(chunk)
        return bytes(data)

    def _send(self, payload: bytes, opcode: int = 1):
        mask = os.urandom(4)
        size = len(payload)
        header = bytes([0x80 | opcode])
        if size < 126:
            header += bytes([0x80 | size])
        elif size < 65536:
            header += bytes([0x80 | 126]) + struct.pack("!H", size)
        else:
            header += bytes([0x80 | 127]) + struct.pack("!Q", size)
        self.sock.sendall(header + mask + bytes(value ^ mask[index % 4] for index, value in enumerate(payload)))

    def call(self, method: str, params=None):
        self.sequence += 1
        sequence = self.sequence
        self._send(json.dumps({"id": sequence, "method": method, "params": params or {}}).encode())
        fragments = bytearray()
        while True:
            first, second = self._read(2)
            size = second & 0x7F
            if size == 126:
                size = struct.unpack("!H", self._read(2))[0]
            elif size == 127:
                size = struct.unpack("!Q", self._read(8))[0]
            mask = self._read(4) if second & 0x80 else None
            payload = self._read(size)
            if mask:
                payload = bytes(value ^ mask[index % 4] for index, value in enumerate(payload))
            opcode = first & 0x0F
            if opcode == 9:
                self._send(payload, 10)
                continue
            if opcode == 8:
                raise RuntimeError("Chrome closed the debugger connection")
            fragments.extend(payload)
            if not first & 0x80:
                continue
            message = json.loads(fragments)
            fragments.clear()
            if message.get("method") == "Runtime.exceptionThrown":
                self.exceptions.append(message["params"])
            if message.get("id") == sequence:
                if "error" in message:
                    raise RuntimeError(message["error"])
                return message.get("result", {})

    def evaluate(self, expression: str):
        result = self.call("Runtime.evaluate", {"expression": expression, "returnByValue": True})
        if "exceptionDetails" in result:
            raise RuntimeError(result["exceptionDetails"])
        return result.get("result", {}).get("value")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fixture", type=Path, nargs='?')
    parser.add_argument("--url", help="Test an already running board Web endpoint instead of a fixture")
    parser.add_argument("--browser", default=shutil.which("google-chrome") or shutil.which("chromium"))
    args = parser.parse_args()
    if not args.browser:
        print("SKIP: no Chrome/Chromium installed")
        return 77
    if bool(args.fixture) == bool(args.url):
        parser.error('Choose exactly one fixture executable or --url')
    fixture = subprocess.Popen([str(args.fixture.resolve())], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True) if args.fixture else None
    chrome = None
    try:
        url = args.url if args.url else f'http://127.0.0.1:{int(fixture.stdout.readline().strip())}/'
        with tempfile.TemporaryDirectory(prefix="sp-preview-browser-") as directory:
            profile = Path(directory) / "profile"
            with open(Path(directory) / "chrome.log", "w") as log:
                chrome = subprocess.Popen([
                    args.browser, "--headless=new", "--no-sandbox", "--disable-gpu", "--disable-dev-shm-usage",
                    "--no-first-run", "--no-default-browser-check", "--remote-debugging-port=0",
                    f"--user-data-dir={profile}", "about:blank",
                ], stdout=log, stderr=log)
                active_port = profile / "DevToolsActivePort"
                deadline = time.monotonic() + 15
                while not active_port.exists() and time.monotonic() < deadline:
                    if chrome.poll() is not None:
                        raise RuntimeError("Chrome exited before enabling the debugger")
                    time.sleep(0.1)
                debugging_port = int(active_port.read_text().splitlines()[0])
                with urllib.request.urlopen(f"http://127.0.0.1:{debugging_port}/json/list", timeout=5) as response:
                    page = next(item for item in json.load(response) if item["type"] == "page")
                client = WebSocket(page["webSocketDebuggerUrl"])
                client.call("Runtime.enable")
                client.call("Page.enable")
                client.call("Page.navigate", {"url": url})
                deadline = time.monotonic() + 15
                state = {}
                while time.monotonic() < deadline:
                    state = client.evaluate("""(()=>{const img=document.getElementById('preview');return {width:img?.naturalWidth||0,height:img?.naturalHeight||0,status:document.getElementById('status')?.textContent||'',plan:document.getElementById('plan')?.textContent||''}})()""")
                    status = json.loads(state['status']) if state['status'].startswith('{') else {}
                    plan = json.loads(state['plan']) if state['plan'].startswith('{') else {}
                    if 0 < state["width"] <= 640 and (status.get('planning_only') is True or status.get('mode') == 'planning_only') and plan.get('control') is False:
                        break
                    time.sleep(0.1)
                else:
                    raise AssertionError(f"Preview/status failed to render: {state}")
                client.evaluate("document.getElementById('raw').click()")
                assert client.evaluate("document.getElementById('raw').getAttribute('aria-pressed')") == "true"
                assert "overlay=0" in client.evaluate("document.getElementById('preview').src")
                client.evaluate("document.getElementById('overlay').click()")
                assert client.evaluate("document.getElementById('overlay').getAttribute('aria-pressed')") == "true"
                assert not client.exceptions, client.exceptions
                client.sock.close()
                print("PASS: real Chrome renders JPEG + status/plan JSON; raw/overlay switching works without JavaScript exceptions")
    finally:
        for process in [chrome, fixture]:
            if process is not None and process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
