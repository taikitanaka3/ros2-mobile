import json
from typing import Any

import pytest

from bridge.node import BridgeNode, StreamBinding
from bridge.webrtc import (
    ROOM_PATTERN,
    SignalingClient,
    WebRtcSubscriber,
    generate_room_code,
)


class FakePublisher:
    def __init__(self) -> None:
        self.messages: list[Any] = []

    def publish(self, message: Any) -> None:
        self.messages.append(message)


class FakePublisherFactory:
    def __init__(self) -> None:
        self.publishers: dict[str, FakePublisher] = {}

    def create_publisher(self, topic: str, message_type: str, **_: Any) -> FakePublisher:
        return self.publishers.setdefault(topic, FakePublisher())


def _start_bridge() -> tuple[WebRtcSubscriber, FakePublisherFactory]:
    bindings = [StreamBinding("joy", "custom/key", "/joy")]
    subscriber = WebRtcSubscriber(
        bindings, SignalingClient("http://localhost:1", generate_room_code())
    )
    factory = FakePublisherFactory()
    BridgeNode(subscriber, factory, bindings).start()
    return subscriber, factory


def test_message_reaches_the_bound_ros_publisher() -> None:
    subscriber, factory = _start_bridge()
    payload = {"timestamp_ms": 1, "frame_id": "android_joy", "axes": [0, 1]}

    subscriber.dispatch(json.dumps({"stream": "joy", "payload": payload}))
    subscriber.dispatch(json.dumps({"stream": "joy", "payload": payload}).encode())

    messages = factory.publishers["/joy"].messages
    assert len(messages) == 2
    assert messages[0]["axes"] == [0.0, 1.0]


@pytest.mark.parametrize(
    "message",
    [
        "not json",
        "[]",
        '{"stream": "joy"}',
        '{"stream": 1, "payload": {}}',
        '{"stream": "joy", "payload": "text"}',
        '{"stream": "imu", "payload": {}}',
        '{"stream": "joy", "payload": {"unexpected": 1}}',
        b"\xff\xfe\x00",
    ],
)
def test_bad_or_unbound_messages_are_ignored(message: Any) -> None:
    subscriber, factory = _start_bridge()

    subscriber.dispatch(message)

    assert factory.publishers["/joy"].messages == []


def test_room_codes() -> None:
    first, second = generate_room_code(), generate_room_code()
    assert first != second
    assert ROOM_PATTERN.fullmatch(first)
    with pytest.raises(ValueError):
        SignalingClient("http://localhost", "short")
    with pytest.raises(ValueError):
        SignalingClient("file:///tmp", first)
