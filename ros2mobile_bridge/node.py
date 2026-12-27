"""ROS 2 output: topics, QoS, message types and publishers. No ROS 2 import."""

from __future__ import annotations

import logging
import time
from typing import Any, Mapping, Protocol, Sequence

from .clock import CLOCK_REWIND_MS, SenderClock
from .joy_watchdog import DEFAULT_JOY_TIMEOUT_S, JoyWatchdog
from .streams import Stream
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
# Reaches every subscriber: one that asks for reliable, the ROS default, gets
# nothing from a best-effort publisher.
DEFAULT_QOS_PROFILE = "reliable"
DEFAULT_QUEUE_SIZE = 10
# A sender chooses the names of its streams, so reports about them are limited.
MAX_SKIPPED_REPORTS = 16
# Nothing but late messages for this long: the clock was set back by less than
# CLOCK_REWIND_MS.
LATE_LIMIT_S = 0.3
# How many seconds must pass before the same stream logs another error.
DEFAULT_ERROR_LOG_COOLDOWN_S = 5.0
# The channels are unordered, so a message older than one already published is
# dropped, unless by more than CLOCK_REWIND_MS.


def _stamp_ms(payload: Mapping[str, Any]) -> int | None:
    """The sender's time of a payload, or None if it does not carry one."""
    stamp = payload.get("timestamp_ms")
    offset = payload.get("timestamp_offset_ms", 0)
    if type(stamp) is int and type(offset) is int:
        return stamp + offset
    return None


class RosPublisher(Protocol):
    def publish(self, message: Mapping[str, Any]) -> None: ...


class RosPublisherFactory(Protocol):
    """Creates ROS publishers without importing ROS 2 here."""

    def create_publisher(
        self, topic: str, message_type: str, *, qos_profile: str, queue_size: int
    ) -> RosPublisher: ...


class BridgeNode:
    """Publishes ``(stream, payload)`` pairs as ROS message dicts.

    Call it from one thread. ``topics`` maps each enabled stream to its ROS topic.
    QoS is set here by the host; messages cannot change it. Ordering and the
    joystick release use the sender's time; ``sync_clock`` changes only the
    stamps that are published.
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
        plugins: Sequence[Stream] = (),
        sync_clock: bool = False,
    ) -> None:
        self._plugins = {stream.name: stream for stream in plugins}
        self._types = {
            **ROS_MESSAGE_TYPES,
            **{stream.name: stream.message_type for stream in plugins},
        }
        self._publisher_factory = publisher_factory
        self._topics = dict(topics)
        self._qos_profile = default_qos_profile
        self._queue_size = default_queue_size
        self._logger = logger or logging.getLogger(__name__)
        self._error_log_cooldown_s = error_log_cooldown_s
        self._last_error_log: dict[str, float] = {}
        self._skipped: set[str] = set()
        # stream -> newest time published from this sender
        self._newest_ms: dict[str, int] = {}
        # stream -> when the messages dropped as late since the last good one began
        self._late_since: dict[str, float] = {}
        # time of the watchdog's neutral Joy: input from before it stays released
        self._released_ms = 0
        self._clock = SenderClock(self._logger, corrected=sync_clock)
        self._sync_clock = sync_clock
        self._joy_watchdog = JoyWatchdog(self._publish_neutral, joy_timeout_s)
        # (stream, compressed image) -> publisher, so at most two per stream
        self._publishers: dict[tuple[str, bool], RosPublisher] = {}
        for stream in self._topics:
            if stream not in CAMERA_STREAMS:
                self._publisher(stream, compressed=False)

    def handle(self, stream: str, payload: Mapping[str, Any]) -> None:
        """Publish one received payload. Never raises for a bad one.

        A payload that arrives after a newer one of its stream is dropped.
        """
        stamp = _stamp_ms(payload)
        newest = self._newest_ms.get(stream)
        rewound = False
        if stamp is not None and newest is not None:
            rewound = newest - stamp > CLOCK_REWIND_MS
            released = self._released_ms if stream == "joy" else 0
            if stamp < max(newest, released) and not rewound:
                now = time.monotonic()
                if now - self._late_since.setdefault(stream, now) <= LATE_LIMIT_S:
                    return
                rewound = True
        self._late_since.pop(stream, None)
        if not self._publish(stream, payload, from_sender=True, rewound=rewound):
            return
        if stamp is not None:
            self._newest_ms[stream] = stamp
        if stream == "joy":
            if rewound:
                self._released_ms = 0
            self._joy_watchdog.feed(payload)

    def release(self) -> None:
        """The sender is gone: do not leave its joystick input in effect."""
        self._joy_watchdog.reset()
        # The next sender has its own clock.
        self._newest_ms.clear()
        self._late_since.clear()
        self._skipped.clear()
        self._released_ms = 0
        self._clock.reset()

    def _publish_neutral(self, payload: Mapping[str, Any]) -> None:
        if self._publish("joy", payload):
            self._released_ms = _stamp_ms(payload) or 0

    def _publish(
        self,
        stream: str,
        payload: Mapping[str, Any],
        *,
        from_sender: bool = False,
        rewound: bool = False,
    ) -> bool:
        if stream not in self._topics:
            self._report_skipped(stream)
            return False
        try:
            plugin = self._plugins.get(stream)
            message = (
                validate_and_transform(stream, payload)
                if plugin is None
                else plugin.transform(payload)
            )
            compressed = stream in CAMERA_STREAMS and "format" in message
            stamp = _stamp_ms(payload)
            if stamp is not None:
                if from_sender:
                    self._clock.observe(stamp, rewound=rewound)
                if self._sync_clock:
                    message = self._clock.correct(stream, message)
            self._publisher(stream, compressed=compressed).publish(message)
            return True
        except Exception as exc:
            now = time.monotonic()
            last = self._last_error_log.get(stream)
            if last is None or now - last >= self._error_log_cooldown_s:
                self._last_error_log[stream] = now
                self._logger.warning("Could not publish stream=%s: %s", stream, exc)
            return False

    def _report_skipped(self, stream: str) -> None:
        """Say it once per stream and sender, whose screen shows them as sent."""
        if stream in self._skipped or len(self._skipped) >= MAX_SKIPPED_REPORTS:
            return
        self._skipped.add(stream)
        if stream in self._types:
            reason = "it is not among the --only streams"
        else:
            reason = "unknown stream"
        self._logger.warning("Not publishing stream=%.64r: %s", stream, reason)

    def _publisher(self, stream: str, *, compressed: bool) -> RosPublisher:
        publisher = self._publishers.get((stream, compressed))
        if publisher is None:
            ros_topic = self._topics[stream]
            message_type = self._types[stream]
            if compressed:
                # image_transport convention: <base topic>/compressed
                ros_topic += COMPRESSED_TOPIC_SUFFIX
                message_type = COMPRESSED_IMAGE_TYPE
            publisher = self._publisher_factory.create_publisher(
                ros_topic,
                message_type,
                qos_profile=self._qos_profile,
                queue_size=self._queue_size,
            )
            self._publishers[stream, compressed] = publisher
            self._logger.info(
                "Publisher stream=%s ros=%s type=%s", stream, ros_topic, message_type
            )
        return publisher
