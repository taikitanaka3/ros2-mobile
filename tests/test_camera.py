import base64
from typing import Any

from fakes import FakePublisherFactory

from ros2mobile_bridge.node import BridgeNode
from ros2mobile_bridge.transform import validate_and_transform

DATA = b"\xff\xd8image-bytes\xff\xd9"


def _payload(encoding: str, **extra: Any) -> dict[str, Any]:
    return {
        "timestamp_ms": 1,
        "frame_id": "web_camera",
        "encoding": encoding,
        "width": 4,
        "height": 2,
        "data_base64": base64.b64encode(DATA).decode("ascii"),
        **extra,
    }


def _bridge() -> tuple[Any, FakePublisherFactory]:
    factory = FakePublisherFactory()
    node = BridgeNode(factory, {"camera": "/cam/image_raw"})
    return lambda payload: node.handle("camera", payload), factory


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


def test_the_host_sets_qos() -> None:
    factory = FakePublisherFactory()
    node = BridgeNode(
        factory,
        {"camera": "/cam/image_raw"},
        default_qos_profile="reliable",
        default_queue_size=3,
    )

    for overrides in ({}, {"qos_profile": "best_effort", "queue_depth": 10}):
        node.handle("camera", _payload("jpeg", **overrides))

    assert factory.created == [
        ("/cam/image_raw/compressed", "sensor_msgs/msg/CompressedImage", "reliable", 3)
    ]
