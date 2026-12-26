"""A signaling address that cannot be used: one line saying why, and an exit."""

import errno
import logging
import socket
import subprocess
import sys
from pathlib import Path

import pytest

from ros2mobile_bridge import cli

pytest.importorskip("aiortc")

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def taken():
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        listener.listen()
        yield listener.getsockname()[1]


def run(caplog, *args: str) -> str:
    code = cli.run(["--output", "json", *args])
    assert code == 1
    (record,) = [r for r in caplog.records if r.levelno >= logging.ERROR]
    assert record.exc_info is None
    return record.getMessage()


def test_port_in_use(caplog, taken) -> None:
    text = run(caplog, "--signal-host", "127.0.0.1", "--signal-port", str(taken))
    assert f"port {taken} is already in use" in text.lower()
    assert "ros2mobile-bridge" in text and "--signal-port" in text


@pytest.mark.parametrize(
    "error, expected",
    [
        (OSError(errno.EADDRNOTAVAIL, "x"), "not an address of this computer"),
        (PermissionError(errno.EACCES, "x"), "permission"),
        (socket.gaierror(socket.EAI_NONAME, "x"), "cannot be resolved"),
    ],
)
def test_other_address_errors(caplog, monkeypatch, error, expected) -> None:
    def fail(*args, **kwargs):
        raise error

    monkeypatch.setattr(cli, "LocalWebRtcReceiver", fail)
    assert expected in run(caplog, "--signal-host", "host.example", "--signal-port", "80")


def test_an_unexpected_error_is_not_hidden(caplog, monkeypatch) -> None:
    def fail(*args, **kwargs):
        raise OSError(errno.EMFILE, "too many open files")

    monkeypatch.setattr(cli, "LocalWebRtcReceiver", fail)
    assert cli.run(["--output", "json"]) == 1
    assert any(r.exc_info for r in caplog.records)


@pytest.mark.parametrize("output", ["json", "dds"])
def test_the_process_ends_without_a_traceback(taken, output: str) -> None:
    if output == "dds":
        pytest.importorskip("cyclonedds")
    extra = ["--localhost-only", "--ros-domain-id", "147"] if output == "dds" else []
    result = subprocess.run(
        [sys.executable, "-m", "ros2mobile_bridge", "--output", output, *extra,
         "--signal-host", "127.0.0.1", "--signal-port", str(taken)],
        cwd=ROOT, capture_output=True, text=True, timeout=20,
    )
    assert result.returncode == 1
    assert "already in use" in result.stderr and "Traceback" not in result.stderr
    assert result.stdout == ""
