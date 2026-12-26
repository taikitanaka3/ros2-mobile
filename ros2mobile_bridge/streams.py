"""Streams added by a plugin file, next to the built-in ones.

A plugin is a Python file that defines ``STREAMS``, a list of ``Stream``. It is
run with the rights of the bridge: load only files you trust.
"""

from __future__ import annotations

import contextlib
import math
import re
import runpy
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Mapping

from .schema_validation import SchemaValidationError, _validate_node
from .transform import header

__all__ = ["Stream", "header", "load_plugin"]

_NAME = re.compile(r"[a-z][a-z0-9_]*")
_TYPE = re.compile(r"[a-z][a-z0-9_]*/msg/[A-Za-z][A-Za-z0-9]*")


@dataclass(frozen=True)
class Stream:
    """One extra ``{"stream", "payload"}`` kind.

    ``schema`` is a JSON schema (the subset the built-in ones use) and ``convert``
    turns a payload that satisfies it into the fields of ``message_type``.
    ``header(payload)`` gives the value for a ``std_msgs/Header`` field, from the
    payload's ``timestamp_ms`` and ``frame_id``; make the schema require them.
    """

    name: str
    message_type: str  # "package/msg/Name"
    topic: str
    schema: Mapping[str, Any]
    convert: Callable[[Mapping[str, Any]], dict[str, Any]]

    def __post_init__(self) -> None:
        if not _NAME.fullmatch(self.name):
            raise ValueError(f"invalid stream name: {self.name!r}")
        if not _TYPE.fullmatch(self.message_type):
            raise ValueError(f"message_type must be package/msg/Name: {self.message_type!r}")

    def transform(self, payload: Mapping[str, Any]) -> dict[str, Any]:
        _validate_node(self.schema, payload, "$")
        _require_finite(payload, "$")  # also where the schema says nothing
        return self.convert(payload)


def _require_finite(value: Any, path: str) -> None:
    if isinstance(value, Mapping):
        for key, item in value.items():
            _require_finite(item, f"{path}.{key}")
    elif isinstance(value, list):
        for index, item in enumerate(value):
            _require_finite(item, f"{path}[{index}]")
    elif isinstance(value, (int, float)):
        try:
            finite = math.isfinite(value)
        except OverflowError:
            finite = False
        if not finite:
            raise SchemaValidationError(f"{path}: expected a finite number")


def load_plugin(path: str | Path) -> list[Stream]:
    # Standard output belongs to --output json.
    with contextlib.redirect_stdout(sys.stderr):
        streams = runpy.run_path(str(path)).get("STREAMS")
    if not isinstance(streams, (list, tuple)) or not all(
        isinstance(stream, Stream) for stream in streams
    ):
        raise ValueError(f"{path}: expected STREAMS = [Stream(...), ...]")
    return list(streams)
