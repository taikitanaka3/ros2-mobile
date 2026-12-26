"""ROS ``.msg`` definitions -> cyclonedds classes, built at run time.

The standard definitions and the ``.msg`` parser come from rosbags; nothing is
read from a ROS installation.
"""

from __future__ import annotations

import dataclasses
import types as pytypes
from pathlib import Path
from typing import Any, Iterable, Mapping

from cyclonedds.idl import IdlStruct, types as idl
from cyclonedds.idl.annotations import final
from rosbags.typesys import Stores, get_types_from_msg, get_typestore
from rosbags.typesys.store import Nodetype

DISTROS = ("jazzy", "humble")
_PRIMITIVES = {
    "bool": (bool, False), "octet": (idl.byte, 0), "byte": (idl.byte, 0),
    "char": (idl.uint8, 0), "int8": (idl.int8, 0), "uint8": (idl.uint8, 0),
    "int16": (idl.int16, 0), "uint16": (idl.uint16, 0), "int32": (idl.int32, 0),
    "uint32": (idl.uint32, 0), "int64": (idl.int64, 0), "uint64": (idl.uint64, 0),
    "float32": (idl.float32, 0.0), "float64": (idl.float64, 0.0), "string": (str, ""),
}
_BYTES = ("uint8", "octet", "byte", "char")
# The message behind `ros2 node list`.
GRAPH_INFO = "rmw_dds_common/msg/ParticipantEntitiesInfo"


class Types:
    """The message types of one ROS distribution, plus those under ``msg_paths``."""

    def __init__(self, distro: str = "jazzy", msg_paths: Iterable[str | Path] = ()) -> None:
        self.distro = distro
        self.store = get_typestore(Stores[f"ROS2_{distro.upper()}"])
        self._classes: dict[str, type] = {}
        # The GID was 24 bytes up to Humble and is 16 bytes since.
        self.gid_size = 24 if distro == "humble" else 16
        definitions: dict[str, Any] = {}
        for root in map(Path, msg_paths):
            files = sorted(f for f in root.resolve().rglob("*.msg") if f.parent.name == "msg")
            if not files:
                raise ValueError(f"no <package>/msg/*.msg files under {root}")
            for file in files:
                name = f"{file.parent.parent.name}/msg/{file.stem}"
                definitions.update(get_types_from_msg(file.read_text("utf-8"), name))
        self.store.register(definitions)

    def type_hash(self, name: str) -> str | None:
        """RIHS01 type hash, which ROS 2 releases from Iron on exchange."""
        return None if self.distro == "humble" else self.store.hash_rihs01(name)

    def cls(self, name: str) -> type:
        if name in self._classes:
            return self._classes[name]
        if name not in self.store.fielddefs:
            raise ValueError(
                f"unknown message type {name}; add its definition with --msg-path"
            )
        annotations, defaults = {}, {}
        for field, description in self.store.fielddefs[name][1]:
            annotations[field], factory = self._field(description)
            defaults[field] = dataclasses.field(default_factory=factory)
        if not annotations:  # rosidl adds a member to empty messages
            annotations["structure_needs_at_least_one_member"] = idl.uint8
            defaults["structure_needs_at_least_one_member"] = 0
        package, _, short = name.split("/")
        cls = pytypes.new_class(
            short + "_",
            (IdlStruct,),
            {"typename": f"{package}::msg::dds_::{short}_"},
            lambda body: body.update(__annotations__=annotations, **defaults),
        )
        cls = final(dataclasses.dataclass(cls))
        self._classes[name] = cls
        return cls

    def _field(self, description: Any) -> tuple[Any, Any]:
        kind, argument = description
        if kind == Nodetype.BASE:
            base, bound = argument
            if base not in _PRIMITIVES:
                raise ValueError(f"unsupported .msg field type: {base}")
            annotation, zero = _PRIMITIVES[base]
            if base == "string" and bound:
                annotation = idl.bounded_str[bound]
            return annotation, lambda: zero
        if kind == Nodetype.NAME:
            cls = self.cls(argument)
            return cls, cls
        item, length = argument  # ARRAY (fixed) or SEQUENCE (length = bound or 0)
        item_type, item_zero = self._field(item)
        if kind == Nodetype.ARRAY:
            return idl.array[item_type, length], lambda: [
                item_zero() for _ in range(length)
            ]
        if item[0] == Nodetype.BASE and item[1][0] in _BYTES and not length:
            return idl.sequence[idl.uint8], bytes
        if length:
            return idl.sequence[item_type, length], list
        return idl.sequence[item_type], list

    def build(self, name: str, value: Mapping[str, Any]) -> Any:
        """Nested dict -> message object. Missing fields stay zero."""
        cls = self.cls(name)
        fields = dict(self.store.fielddefs[name][1])
        unknown = set(value) - set(fields)
        if unknown:
            raise ValueError(f"{name}: unknown fields {sorted(unknown)}")
        return cls(**{k: self._value(fields[k], v) for k, v in value.items()})

    def _value(self, description: Any, value: Any) -> Any:
        kind, argument = description
        if kind == Nodetype.BASE:
            return value
        if kind == Nodetype.NAME:
            return self.build(argument, value) if isinstance(value, Mapping) else value
        item = argument[0]
        if item[0] == Nodetype.NAME:
            return [self._value(item, v) for v in value]
        # Byte arrays stay bytes: images are not turned into lists of integers.
        if isinstance(value, (bytes, bytearray, memoryview)):
            return bytes(value)
        if kind == Nodetype.SEQUENCE and not argument[1] and item[1][0] in _BYTES:
            return bytes(value)
        return list(value)
