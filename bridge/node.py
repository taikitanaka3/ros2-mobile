"""ROS 2 output: topics, QoS, message types and publishers. No ROS 2 import."""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass
from typing import Any, Mapping, Protocol

from .joy_watchdog import DEFAULT_JOY_TIMEOUT_S, JoyWatchdog
from .transform import validate_and_transform

ROS_MESSAGE_TYPES = {
    "imu": "sensor_msgs/msg/Imu",
    "gps": "sensor_msgs/msg/NavSatFix",
    "battery": "sensor_msgs/msg/BatteryState",
    "camera": "sensor_msgs/msg/Image",
    "front_camera": "sensor_msgs/msg/Image",
    "joy": "sensor_msgs/msg/Joy",
    "magnetometer": "sensor_msgs/msg/MagneticField",
    "barometer": "sensor_msgs/msg/FluidPressure",
    "infrared": "sensor_msgs/msg/Range",
    "thermal": "std_msgs/msg/Float32",
}
# Camera streams pick Image or CompressedImage from each frame's encoding, so
# their publishers are created when the first such frame arrives.
CAMERA_STREAMS = ("camera", "front_camera")
COMPRESSED_IMAGE_TYPE = "sensor_msgs/msg/CompressedImage"
COMPRESSED_TOPIC_SUFFIX = "/compressed"
DEFAULT_TOPICS: Mapping[str, str] = {
    **{stream: f"/ros2mobile/{stream}" for stream in ROS_MESSAGE_TYPES},
    **{stream: f"/ros2mobile/{stream}/image_raw" for stream in CAMERA_STREAMS},
}
QOS_PROFILES = {"best_effort", "reliable"}
DEFAULT_QOS_PROFILE = "best_effort"
DEFAULT_QUEUE_SIZE = 10
# How many seconds must pass before the same stream logs another error.
DEFAULT_ERROR_LOG_COOLDOWN_S = 5.0


class RosPublisher(Protocol):
    def publish(self, message: Mapping[str, Any]) -> None: ...


class RosPublisherFactory(Protocol):
    """Creates ROS publishers without importing ROS 2 here."""

    def create_publisher(
        self, topic: str, message_type: str, *, qos_profile: str, queue_size: int
    ) -> RosPublisher: ...


@dataclass(frozen=True)
class RouteState:
    ros_topic: str
    publisher: RosPublisher | None  # None for camera streams (created lazily)
    qos_profile: str
    queue_size: int


class BridgeNode:
    """Publishes ``(stream, payload)`` pairs as ROS message dicts.

    Call it from one thread. ``topics`` maps each enabled stream to its ROS topic.
    """

    def __init__(
        self,
        publisher_factory: RosPublisherFactory,
        topics: Mapping[str, str] = DEFAULT_TOPICS,
        *,
        default_qos_profile: str = DEFAULT_QOS_PROFILE,
        default_queue_size: int = DEFAULT_QUEUE_SIZE,
        joy_timeout_s: float = DEFAULT_JOY_TIMEOUT_S,
        error_log_cooldown_s: float = DEFAULT_ERROR_LOG_COOLDOWN_S,
        logger: logging.Logger | None = None,
    ) -> None:
        self._publisher_factory = publisher_factory
        self._logger = logger or logging.getLogger(__name__)
        self._error_log_cooldown_s = error_log_cooldown_s
        self._last_error_log: dict[str, float] = {}
        self._joy_watchdog = JoyWatchdog(
            lambda payload: self._publish("joy", payload), joy_timeout_s
        )
        self._routes: dict[str, RouteState] = {}
        # (stream, message_type, qos, depth) -> publisher, for camera streams
        self._camera_publishers: dict[tuple[str, str, str, int], RosPublisher] = {}
        for stream, ros_topic in topics.items():
            publisher = (
                None
                if stream in CAMERA_STREAMS
                else publisher_factory.create_publisher(
                    ros_topic,
                    ROS_MESSAGE_TYPES[stream],
                    qos_profile=default_qos_profile,
                    queue_size=default_queue_size,
                )
            )
            self._routes[stream] = RouteState(
                ros_topic, publisher, default_qos_profile, default_queue_size
            )
            self._logger.info(
                "Route stream=%s ros=%s type=%s",
                stream,
                ros_topic,
                ROS_MESSAGE_TYPES[stream],
            )

    def handle(self, stream: str, payload: Mapping[str, Any]) -> None:
        """Publish one received payload. Never raises for a bad one."""
        if self._publish(stream, payload) and stream == "joy":
            self._joy_watchdog.feed(payload)

    def release(self) -> None:
        """The sender is gone: do not leave its joystick input in effect."""
        self._joy_watchdog.reset()

    def _publish(self, stream: str, payload: Mapping[str, Any]) -> bool:
        route = self._routes.get(stream)
        if route is None:
            return False  # not enabled
        try:
            requested_qos = _parse_qos_profile(
                payload.get("qos_profile"), route.qos_profile
            )
            requested_queue = _parse_queue_size(
                payload.get("queue_depth"), route.queue_size
            )
            if (requested_qos, requested_queue) != (
                route.qos_profile,
                route.queue_size,
            ):
                publisher = None  # camera publishers are cached by QoS
                if route.publisher is not None:
                    publisher = self._publisher_factory.create_publisher(
                        route.ros_topic,
                        ROS_MESSAGE_TYPES[stream],
                        qos_profile=requested_qos,
                        queue_size=requested_queue,
                    )
                route = RouteState(
                    route.ros_topic, publisher, requested_qos, requested_queue
                )
                self._routes[stream] = route
                self._logger.info(
                    "Updated route qos stream=%s qos=%s depth=%s",
                    stream,
                    requested_qos,
                    requested_queue,
                )

            message = validate_and_transform(stream, payload)
            publisher = route.publisher or self._camera_publisher(
                stream, route, message
            )
            publisher.publish(message)
            return True
        except Exception as exc:
            now = time.monotonic()
            last = self._last_error_log.get(stream)
            if last is None or now - last >= self._error_log_cooldown_s:
                self._last_error_log[stream] = now
                self._logger.warning("Could not publish stream=%s: %s", stream, exc)
            return False

    def _camera_publisher(
        self, stream: str, route: RouteState, message: Mapping[str, Any]
    ) -> RosPublisher:
        compressed = "format" in message
        message_type = (
            COMPRESSED_IMAGE_TYPE if compressed else ROS_MESSAGE_TYPES[stream]
        )
        key = (stream, message_type, route.qos_profile, route.queue_size)
        publisher = self._camera_publishers.get(key)
        if publisher is None:
            # image_transport convention: <base topic>/compressed
            ros_topic = route.ros_topic + (
                COMPRESSED_TOPIC_SUFFIX if compressed else ""
            )
            publisher = self._publisher_factory.create_publisher(
                ros_topic,
                message_type,
                qos_profile=route.qos_profile,
                queue_size=route.queue_size,
            )
            self._camera_publishers[key] = publisher
            self._logger.info(
                "Camera publisher stream=%s ros=%s type=%s",
                stream,
                ros_topic,
                message_type,
            )
        return publisher


def _parse_qos_profile(value: Any, default: str) -> str:
    if value is None:
        return default
    if value not in QOS_PROFILES:
        raise ValueError(f"Unsupported qos_profile: {value!r}")
    return value


def _parse_queue_size(value: Any, default: int) -> int:
    if value is None:
        return default
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ValueError(f"queue_depth must be a positive integer, got {value!r}")
    return value
