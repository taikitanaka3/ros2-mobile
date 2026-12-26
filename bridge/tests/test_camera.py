import base64
from typing import Any

from bridge.node import BridgeNode, StreamBinding
from bridge.transform import validate_and_transform

DATA = b"\xff\xd8image-bytes\xff\xd9"


def _payload(encoding: str, **extra: Any) -> dict[str, Any]:
    return {
        "timestamp_ms": 1,
        "frame_id": "android_camera",
        "encoding": encoding,
        "width": 4,
        "height": 2,
        "data_base64": base64.b64encode(DATA).decode("ascii"),
        **extra,
    }


class Subscriber:
    def __init__(self) -> None:
        self.callbacks: dict[str, Any] = {}

    def subscribe(self, topic: str, callback: Any) -> None:
        self.callbacks[topic] = callback


class Publisher:
    def __init__(self) -> None:
        self.messages: list[Any] = []

    def publish(self, message: Any) -> None:
        self.messages.append(message)


class Factory:
    def __init__(self) -> None:
        self.created: list[tuple[str, str, str, int]] = []
        self.publishers: list[Publisher] = []

    def create_publisher(
        self, topic: str, message_type: str, *, qos_profile: str, queue_size: int
    ) -> Publisher:
        self.created.append((topic, message_type, qos_profile, queue_size))
        self.publishers.append(Publisher())
        return self.publishers[-1]


def _bridge() -> tuple[Any, Factory]:
    subscriber, factory = Subscriber(), Factory()
    binding = StreamBinding("camera", "key", "/cam/image_raw")
    BridgeNode(subscriber, factory, [binding]).start()
    return subscriber.callbacks["key"], factory


def test_jpeg_and_png_become_compressed_images() -> None:
    for encoding in ("jpeg", "png"):
        message = validate_and_transform("camera", _payload(encoding))
        assert message["format"] == encoding
        assert message["data"] == DATA
        assert set(message) == {"header", "format", "data"}


def test_raw_encodings_stay_images() -> None:
    message = validate_and_transform("camera", _payload("mono8"))
    assert message["step"] == 4
    assert message["data"] == list(DATA)


def test_publishers_are_created_on_demand_per_type() -> None:
    send, factory = _bridge()
    assert factory.created == []

    send(_payload("jpeg"))
    send(_payload("jpeg"))
    send(_payload("rgb8"))

    assert factory.created == [
        ("/cam/image_raw/compressed", "sensor_msgs/msg/CompressedImage", "best_effort", 10),
        ("/cam/image_raw", "sensor_msgs/msg/Image", "best_effort", 10),
    ]
    assert [len(p.messages) for p in factory.publishers] == [2, 1]


def test_qos_overrides_still_apply() -> None:
    send, factory = _bridge()

    send(_payload("jpeg"))
    send(_payload("jpeg", qos_profile="reliable", queue_depth=3))

    assert factory.created[-1] == (
        "/cam/image_raw/compressed",
        "sensor_msgs/msg/CompressedImage",
        "reliable",
        3,
    )
    assert [len(p.messages) for p in factory.publishers] == [1, 1]
