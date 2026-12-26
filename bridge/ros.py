"""rclpy side of the output: message classes, field assignment and QoS."""

from __future__ import annotations

import array
import importlib
import logging
from typing import Any, Mapping

LOGGER = logging.getLogger(__name__)

SENSOR_MESSAGE_CLASS_NAMES = {
    "sensor_msgs/msg/Imu": "Imu",
    "sensor_msgs/msg/NavSatFix": "NavSatFix",
    "sensor_msgs/msg/BatteryState": "BatteryState",
    "sensor_msgs/msg/Image": "Image",
    "sensor_msgs/msg/CompressedImage": "CompressedImage",
    "sensor_msgs/msg/Joy": "Joy",
    "sensor_msgs/msg/MagneticField": "MagneticField",
    "sensor_msgs/msg/FluidPressure": "FluidPressure",
    "sensor_msgs/msg/Range": "Range",
    "std_msgs/msg/Float32": "Float32",
}


def build_message_type_map(sensor_msgs_msg: Any, std_msgs_msg: Any) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for ros_message_type, class_name in SENSOR_MESSAGE_CLASS_NAMES.items():
        if ros_message_type.startswith("std_msgs/"):
            module = std_msgs_msg
        else:
            module = sensor_msgs_msg
        message_class = getattr(module, class_name, None)
        if message_class is None:
            raise RuntimeError(
                f"{ros_message_type}.{class_name} is missing. Verify ROS2 message packages."
            )
        result[ros_message_type] = message_class
    return result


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


class RosPublisherFactoryAdapter:
    def __init__(
        self,
        node: Any,
        message_type_map: Mapping[str, Any],
        queue_size: int,
        default_qos: str,
        rclpy_qos: Any | None,
    ) -> None:
        self._node = node
        self._message_type_map = dict(message_type_map)
        self._queue_size = queue_size
        self._default_qos = default_qos
        self._rclpy_qos = rclpy_qos

    def create_publisher(
        self,
        topic: str,
        message_type: str,
        *,
        qos_profile: str | None = None,
        queue_size: int | None = None,
    ) -> _RosPublisherAdapter:
        message_class = self._message_type_map.get(message_type)
        if message_class is None:
            raise ValueError(f"Unsupported ROS message type: {message_type}")
        requested_qos = (qos_profile or self._default_qos).strip().lower()
        requested_queue_size = queue_size or self._queue_size
        if requested_queue_size <= 0:
            raise ValueError("queue_size must be > 0")
        qos_obj = _build_ros_qos_profile(
            self._rclpy_qos, requested_qos, requested_queue_size
        )
        publisher = self._node.create_publisher(message_class, topic, qos_obj)
        return _RosPublisherAdapter(publisher, message_class)


def load_rclpy_qos_module() -> Any | None:
    try:
        return importlib.import_module("rclpy.qos")
    except ImportError:
        LOGGER.warning(
            "rclpy.qos is not available; falling back to integer queue depth publishers."
        )
        return None


def _build_ros_qos_profile(
    rclpy_qos: Any | None, qos_profile: str, queue_size: int
) -> Any:
    if rclpy_qos is None:
        return queue_size

    qos_profile_cls = getattr(rclpy_qos, "QoSProfile", None)
    reliability_policy = getattr(rclpy_qos, "ReliabilityPolicy", None)
    if qos_profile_cls is None or reliability_policy is None:
        return queue_size

    profile = qos_profile_cls(depth=queue_size)
    if qos_profile == "reliable":
        profile.reliability = reliability_policy.RELIABLE
    else:
        profile.reliability = reliability_policy.BEST_EFFORT
    return profile
