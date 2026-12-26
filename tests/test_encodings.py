"""Terminals and pipes that are not UTF-8, such as cp932 on Japanese Windows."""

import io
import json
import sys

import pytest

from ros2mobile_bridge.cli import _print_qr
from ros2mobile_bridge.json_output import JsonOutput


def terminal(encoding: str, errors: str) -> io.TextIOWrapper:
    return io.TextIOWrapper(io.BytesIO(), encoding=encoding, errors=errors)


@pytest.mark.parametrize("encoding, compact", [("utf-8", True), ("cp932", False), ("ascii", False)])
def test_qr_code(monkeypatch, encoding, compact) -> None:
    pytest.importorskip("segno")
    stderr = terminal(encoding, "backslashreplace")  # as Python sets it up
    monkeypatch.setattr(sys, "stderr", stderr)
    _print_qr("https://app.example/#key=abc")
    stderr.flush()
    text = stderr.buffer.getvalue().decode(encoding)
    assert text.strip()
    assert "\\u" not in text
    assert ("\u2588" in text) is compact


@pytest.mark.parametrize("encoding", ["utf-8", "cp932", "ascii"])
def test_json_text(monkeypatch, encoding) -> None:
    monkeypatch.setattr(sys, "stdout", sys.stdout)  # JsonOutput redirects it
    stream = terminal(encoding, "strict")
    output = JsonOutput(stream=stream)
    values = ["日本語", "é😀", "\ud800"]
    for value in values:
        output.write({"data": value})
    output.close()
    lines = stream.buffer.getvalue().decode("ascii").splitlines()
    assert [json.loads(line)["data"] for line in lines] == values
