"""What every output shares. No ROS 2 import.

An output is a ``RosPublisherFactory`` that can also ``spin`` until the process
is asked to stop and ``close``.
"""

from __future__ import annotations

import signal
import threading
from typing import Any, Mapping


class OutputUnavailable(RuntimeError):
    """The requested output cannot be used here; the message says what to do."""


# SIGHUP: the terminal was closed or the SSH session ended.
_STOP_SIGNALS = ("SIGINT", "SIGTERM", "SIGHUP")


class WaitingOutput:
    """Waits for the signals that end the bridge, and keeps them from cutting off
    the shutdown, which releases a held joystick."""

    def __init__(self) -> None:
        self._stop = threading.Event()
        self._handlers: dict[int, Any] = {}

    def spin(self) -> None:
        """Block until ``stop`` or one of the signals."""
        for name in _STOP_SIGNALS:
            number = getattr(signal, name, None)  # Windows has no SIGHUP
            # Under nohup SIGHUP is ignored, and stays so.
            if number is None or (
                name == "SIGHUP" and signal.getsignal(number) == signal.SIG_IGN
            ):
                continue
            self._handlers[number] = signal.signal(number, lambda *_: self.stop())
        while not self._stop.is_set():
            self._wait()

    def _wait(self) -> None:
        # With a timeout, so that Windows delivers Ctrl+C too.
        self._stop.wait(0.5)

    def stop(self) -> None:
        self._stop.set()

    def close(self) -> None:
        # Kept until now: a second signal (uvx forwards one too) must not count.
        for number, handler in self._handlers.items():
            signal.signal(number, handler)
        self._handlers.clear()


def to_ros_layout(value: Any) -> Any:
    """Turn every ``{stamp_ms, frame_id}`` header into ``std_msgs/Header`` fields."""
    if isinstance(value, Mapping):
        result = {key: to_ros_layout(item) for key, item in value.items()}
        if result.keys() == {"stamp_ms", "frame_id"}:
            sec, ms = divmod(result.pop("stamp_ms"), 1000)
            result = {"stamp": {"sec": sec, "nanosec": ms * 1_000_000}, **result}
        return result
    if isinstance(value, list):
        return [to_ros_layout(item) for item in value]
    return value
