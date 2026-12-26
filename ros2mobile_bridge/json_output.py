"""One JSON line per message on standard output; no ROS 2 at all.

``{"topic": ..., "type": ..., "message": {...}}``, with the field names of the ROS
message. Byte arrays are shortened to ``{"bytes": <length>}`` unless ``full_data``,
which writes ``{"base64": ...}``. NaN (not measured) and infinities, which JSON
does not have, are written as ``null``. Everything else the bridge prints, and anything
printed by a plugin, goes to standard error.
"""

from __future__ import annotations

import base64
import json
import math
import sys
from typing import Any, Mapping, TextIO

from .output import WaitingOutput, to_ros_layout


class _Publisher:
    def __init__(self, output: "JsonOutput", topic: str, message_type: str) -> None:
        self._output = output
        self._head = {"topic": topic, "type": message_type}

    def publish(self, message: Mapping[str, Any]) -> None:
        self._output.write({**self._head, "message": to_ros_layout(message)})


def _finite(value: Any) -> Any:
    """``value`` with every non-finite float replaced by None."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, Mapping):
        return {key: _finite(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_finite(item) for item in value]
    return value


class JsonOutput(WaitingOutput):
    def __init__(self, *, full_data: bool = False, stream: TextIO | None = None) -> None:
        super().__init__()
        self._full_data = full_data
        self._stream = stream or sys.stdout
        self._stdout = sys.stdout
        sys.stdout = sys.stderr

    def create_publisher(
        self, topic: str, message_type: str, *, qos_profile: str, queue_size: int
    ) -> _Publisher:
        return _Publisher(self, topic, message_type)

    def _bytes(self, value: Any) -> dict[str, Any]:
        if not isinstance(value, (bytes, bytearray)):
            raise TypeError(f"not JSON serializable: {type(value).__name__}")
        if self._full_data:
            return {"base64": base64.b64encode(value).decode("ascii")}
        return {"bytes": len(value)}

    def write(self, record: Mapping[str, Any]) -> None:
        # Escaped to ASCII: the encoding of a pipe or terminal may lack the characters.
        options = {"default": self._bytes, "allow_nan": False}
        try:
            line = json.dumps(record, **options)
        except ValueError:  # it holds a NaN; only then is it worth a second pass
            line = json.dumps(_finite(record), **options)
        try:
            self._stream.write(line + "\n")
            self._stream.flush()
        except BrokenPipeError:  # the reader is gone, e.g. `| head`
            self.stop()

    def close(self) -> None:
        super().close()
        sys.stdout = self._stdout
