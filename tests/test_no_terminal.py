"""The bridge keeps running when nobody can read what it prints."""

import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

pytest.importorskip("aiortc")
pytestmark = pytest.mark.skipif(not os.path.exists("/dev/full"), reason="needs /dev/full")

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("app_url", [(), ("--app-url", "https://app.example")])
@pytest.mark.parametrize("redirect", ["2>/dev/full", "2>&-", "2>&- <&-"])
def test_starts_and_stops(redirect, app_url) -> None:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    command = [sys.executable, "-m", "ros2mobile_bridge.cli", "--output", "json"]
    command += ["--signal-host", "127.0.0.1", "--signal-port", str(port), *app_url]
    process = subprocess.Popen(
        ["sh", "-c", f'exec "$@" {redirect}', "sh", *command],
        cwd=ROOT,
        stdout=subprocess.DEVNULL,
    )
    try:
        deadline = time.monotonic() + 20
        while True:
            assert process.poll() is None, "the bridge has stopped"
            try:
                socket.create_connection(("127.0.0.1", port), 1).close()
                break
            except OSError:
                assert time.monotonic() < deadline
                time.sleep(0.05)
        time.sleep(0.3)
        assert process.poll() is None
        process.terminate()
        # Python itself exits with 120 when it cannot flush standard error.
        assert process.wait(10) in (0, 120)
    finally:
        process.kill()
        process.wait()
