import base64
from typing import Any

from fakes import FakePublisherFactory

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


def _bridge() -> tuple[Any, FakePublisherFactory]:
    subscriber, factory = Subscriber(), FakePublisherFactory()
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
    assert message["data"] == DATA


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
    assert [len(p.messages) for p in factory.publishers.values()] == [2, 1]


def test_qos_overrides_apply_and_publishers_are_reused() -> None:
    send, factory = _bridge()
    reliable = {"qos_profile": "reliable", "queue_depth": 3}
    default = {"qos_profile": "best_effort", "queue_depth": 10}

    for overrides in (default, reliable, default, reliable):
        send(_payload("jpeg", **overrides))

    topic = "/cam/image_raw/compressed"
    message_type = "sensor_msgs/msg/CompressedImage"
    assert factory.created == [
        (topic, message_type, "best_effort", 10),
        (topic, message_type, "reliable", 3),
    ]
