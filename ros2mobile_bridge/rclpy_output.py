"""Publish with rclpy from a sourced ROS 2 installation."""

from __future__ import annotations

import array
import importlib
import logging
from typing import Any, Mapping

from .output import OutputUnavailable, WaitingOutput

LOGGER = logging.getLogger(__name__)


def message_class(message_type: str) -> Any:
    """``pkg/msg/Name`` -> the class from the sourced workspace."""
    package, _, name = message_type.split("/")
    try:
        return getattr(importlib.import_module(f"{package}.msg"), name)
    except (ImportError, AttributeError) as exc:
        raise OutputUnavailable(
            f"--output rclpy needs ROS 2 and {message_type}: install your ROS 2 "
            "distro, source setup.bash and use a venv with --system-site-packages "
            f"({exc}). Without ROS 2 use --output dds or json."
        ) from exc


def _set_ros_time_from_ms(stamp: Any, timestamp_ms: int) -> None:
    stamp.sec = int(timestamp_ms // 1000)
    stamp.nanosec = int(timestamp_ms % 1000) * 1_000_000


def _assign_ros_fields(
    target: Any, values: Mapping[str, Any], *, path: str = "$"
) -> None:
    for key, value in values.items():
        if key == "stamp_ms":
            if not isinstance(value, int):
                raise TypeError(
                    f"{path}.stamp_ms must be int, got {type(value).__name__}"
                )
            if hasattr(target, "stamp"):
                _set_ros_time_from_ms(target.stamp, value)
                continue
            if hasattr(target, "sec") and hasattr(target, "nanosec"):
                _set_ros_time_from_ms(target, value)
                continue
            raise AttributeError(
                f"{path}: cannot map stamp_ms to {target.__class__.__name__}"
            )

        if not hasattr(target, key):
            raise AttributeError(
                f"{path}: field {key!r} not found in {target.__class__.__name__}"
            )

        current = getattr(target, key)
        if isinstance(value, Mapping):
            _assign_ros_fields(current, value, path=f"{path}.{key}")
            continue
        if isinstance(value, bytes):
            # rclpy takes a uint8[] array as is, without per-element checks.
            value = array.array("B", value)
        setattr(target, key, value)


class _RosPublisherAdapter:
    def __init__(self, publisher: Any, message_class: Any) -> None:
        self._publisher = publisher
        self._message_class = message_class

    def publish(self, message: Mapping[str, Any]) -> None:
        ros_message = self._message_class()
        _assign_ros_fields(ros_message, message)
        self._publisher.publish(ros_message)


class RclpyOutput(WaitingOutput):
    def __init__(self, node_name: str) -> None:
        super().__init__()
        try:
            self._rclpy = importlib.import_module("rclpy")
            self._qos = importlib.import_module("rclpy.qos")
            signals = importlib.import_module("rclpy.signals")
            executors = importlib.import_module("rclpy.executors")
        except ImportError as exc:
            raise OutputUnavailable(
                "--output rclpy needs ROS 2: source setup.bash and use a venv with "
                f"--system-site-packages ({exc}). Without ROS 2 use --output dds or json."
            ) from exc
        self._external_shutdown = executors.ExternalShutdownException
        # rclpy's own handlers would invalidate the publishers at once, before the
        # joystick is released.
        self._rclpy.init(
            args=None, signal_handler_options=signals.SignalHandlerOptions.NO
        )
        self._node = self._rclpy.create_node(node_name)

    def create_publisher(
        self, topic: str, message_type: str, *, qos_profile: str, queue_size: int
    ) -> _RosPublisherAdapter:
        cls = message_class(message_type)
        qos = self._qos.QoSProfile(depth=queue_size)
        qos.reliability = (
            self._qos.ReliabilityPolicy.RELIABLE
            if qos_profile == "reliable"
            else self._qos.ReliabilityPolicy.BEST_EFFORT
        )
        return _RosPublisherAdapter(self._node.create_publisher(cls, topic, qos), cls)

    def spin(self) -> None:
        try:
            super().spin()
        except self._external_shutdown:
            LOGGER.info("Bridge stopped by external shutdown")

    def _wait(self) -> None:
        self._rclpy.spin_once(self._node, timeout_sec=0.5)

    def close(self) -> None:
        self._node.destroy_node()
        if self._rclpy.ok():
            self._rclpy.shutdown()
        super().close()
