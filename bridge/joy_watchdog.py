"""Releases a joystick whose sender went silent while it was deflected.

``sensor_msgs/Joy`` consumers keep acting on the last message. A browser that
turns the joystick off, dies or loses the network cannot be relied on to send a
final neutral one over a channel without retransmission, so the bridge does.
This is best effort and not a safety stop.

Not thread-safe: use it from the thread that receives the messages.
"""

from __future__ import annotations

import asyncio
import statistics
import time
from collections import deque
from typing import Any, Callable, Mapping

from .transform import MAX_TIMESTAMP_MS, validate_and_transform

DEFAULT_JOY_TIMEOUT_S = 0.5
# The wait grows to this many message intervals, so slow senders are not cut off.
INTERVAL_FACTOR = 3.0
# Longest wait that the message rate can ask for, also used while it is unknown.
# The web app's slowest rate is 1 Hz.
MAX_ADAPTIVE_TIMEOUT_S = 3.0


class JoyWatchdog:
    """Passes a neutral copy of the last payload to ``emit``, at most once."""

    def __init__(
        self,
        emit: Callable[[dict[str, Any]], None],
        timeout_s: float = DEFAULT_JOY_TIMEOUT_S,
    ) -> None:
        self._emit = emit
        self._timeout_s = timeout_s  # minimum wait; 0 disables the watchdog
        self._held: Mapping[str, Any] | None = None  # last payload, if not neutral
        self._timer: asyncio.TimerHandle | None = None
        self._intervals: deque[float] = deque(maxlen=5)
        self._last_time: float | None = None
        self._stamp_ms = 0

    def feed(self, payload: Mapping[str, Any]) -> None:
        """Take note of a payload that was just published."""
        if self._timeout_s <= 0:
            return
        try:
            validate_and_transform("joy", payload)
        except Exception:  # whatever BridgeNode rejects, e.g. OverflowError
            return  # it did not reach ROS
        now = time.monotonic()
        if self._last_time is not None:
            interval = now - self._last_time
            if interval > MAX_ADAPTIVE_TIMEOUT_S:
                self._intervals.clear()  # a pause, not the message rate
            else:
                self._intervals.append(interval)
        self._last_time = now
        self._stamp_ms = payload["timestamp_ms"]
        self._cancel_timer()
        if not any(payload["axes"]) and not any(payload.get("buttons", ())):
            self._held = None
            return
        self._held = payload
        try:
            loop = asyncio.get_running_loop()
        except RuntimeError:
            return  # no loop to wait on; flush() still works
        self._timer = loop.call_later(self.timeout(), self.flush)

    def timeout(self) -> float:
        """Seconds of silence after which the joystick is released."""
        adaptive = MAX_ADAPTIVE_TIMEOUT_S
        # The median ignores the odd stall or burst of an unreliable channel.
        if len(self._intervals) >= 2:
            adaptive = min(
                adaptive, INTERVAL_FACTOR * statistics.median(self._intervals)
            )
        return max(self._timeout_s, adaptive)

    def flush(self) -> None:
        """Release now if the last payload was not neutral."""
        self._cancel_timer()
        held, self._held = self._held, None
        if held is None:
            return
        # Stay on the sender's clock: the host's may be behind it, and a stamp
        # that goes backwards gets the message dropped by some consumers.
        elapsed_ms = max(1, round((time.monotonic() - self._last_time) * 1000))
        limit = MAX_TIMESTAMP_MS - max(0, held.get("timestamp_offset_ms", 0))
        neutral = {
            **held,
            "timestamp_ms": min(self._stamp_ms + elapsed_ms, limit),
            "axes": [0.0] * len(held["axes"]),
        }
        if "buttons" in held:
            neutral["buttons"] = [0] * len(held["buttons"])
        self._emit(neutral)

    def reset(self) -> None:
        """Release, then forget the sender's message rate."""
        self.flush()
        self._intervals.clear()
        self._last_time = None

    def _cancel_timer(self) -> None:
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None
