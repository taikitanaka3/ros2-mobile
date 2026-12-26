"""How far the sender's clock is from the host's.

Every message gives ``host time at reception - its time``: the clock offset plus
the delay. The smallest one is the estimate, so late data and old timestamps (a
cached GPS fix) hardly move it. It may grow slowly, to follow clocks that drift.
"""

from __future__ import annotations

import logging
import time
from typing import Any

from .transform import MAX_TIMESTAMP_MS

# A time older by more than this means that a clock was set back.
CLOCK_REWIND_MS = 2000
# The estimate is good enough to report after this long and this many messages.
ESTIMATE_S = 1.0
ESTIMATE_SAMPLES = 5
WARN_OFFSET_MS = 1000
# Two clocks drift apart by less than this: 0.1 ms per second.
MAX_DRIFT = 1e-4
# The host's wall clock moving this much against the monotonic one was set.
HOST_STEP_S = 1.0


class SenderClock:
    """Watches the offset of one connection at a time; ``correct`` applies it."""

    def __init__(self, logger: logging.Logger, *, corrected: bool = False) -> None:
        self._logger = logger
        self._correcting = corrected
        self._corrected: dict[str, int] = {}  # stream -> last corrected stamp
        self.reset()

    def reset(self) -> None:
        """A new sender: its own clock, and its own warning."""
        self._offset_ms: float | None = None  # host - sender
        self._corrected.clear()
        self._warned = False

    def observe(self, stamp_ms: int, *, rewound: bool) -> None:
        """Take note of the time of a message just received."""
        wall, now = time.time(), time.monotonic()
        sample = round(wall * 1000) - stamp_ms
        if self._offset_ms is None or (
            # Either clock was set: estimate again.
            rewound
            or sample < self._offset_ms - CLOCK_REWIND_MS
            or abs((wall - now) - self._host_skew) > HOST_STEP_S
        ):
            self._offset_ms, self._samples, self._fixed = sample, 0, False
            self._since = self._seen = now
            self._host_skew = wall - now
        drift = (now - self._seen) * 1000 * MAX_DRIFT
        self._seen = now
        self._offset_ms = min(self._offset_ms + drift, sample)
        if self._fixed:
            return
        self._samples += 1
        if self._samples >= ESTIMATE_SAMPLES and now - self._since >= ESTIMATE_S:
            self._fixed = True
            self._check()

    def _check(self) -> None:
        offset = self._offset_ms
        if self._warned or offset is None or abs(offset) <= WARN_OFFSET_MS:
            return
        self._warned = True
        self._logger.log(
            logging.INFO if self._correcting else logging.WARNING,
            "Phone clock is %.1f s %s this computer's; %s",
            abs(offset) / 1000,
            "behind" if offset > 0 else "ahead of",
            "published stamps are corrected (--sync-clock)."
            if self._correcting
            else "ROS 2 tools such as tf may drop its data. Set both clocks "
            "automatically, or use --sync-clock.",
        )

    def correct(self, stream: str, message: dict[str, Any]) -> dict[str, Any]:
        """``message`` with its header stamp moved to the host's clock."""
        header = message.get("header")
        if self._offset_ms is None or not header:
            return message
        stamp = header["stamp_ms"] + round(self._offset_ms)
        # The estimate keeps improving: never step a stream back for that.
        last = self._corrected.get(stream, stamp)
        if 0 < last - stamp <= CLOCK_REWIND_MS:
            stamp = last
        stamp = self._corrected[stream] = min(max(stamp, 0), MAX_TIMESTAMP_MS)
        return {**message, "header": {**header, "stamp_ms": stamp}}
