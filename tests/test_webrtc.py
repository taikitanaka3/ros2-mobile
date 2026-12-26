import asyncio
import hashlib
import hmac
import json
from typing import Any

import pytest
from fakes import FakePublisherFactory

from ros2mobile_bridge.node import BridgeNode
from ros2mobile_bridge.webrtc import (
    ROOM_PATTERN,
    RelayWebRtcReceiver,
    SignalingClient,
    generate_pairing_code,
    parse_pairing_code,
    sign_sdp,
    verify_sdp,
)


def _start_bridge() -> tuple[RelayWebRtcReceiver, FakePublisherFactory]:
    factory = FakePublisherFactory()
    node = BridgeNode(factory, {"joy": "/joy"})
    receiver = RelayWebRtcReceiver(
        node.handle,
        SignalingClient("http://localhost:1", generate_pairing_code()),
        on_disconnect=node.release,
    )
    return receiver, factory


def test_message_reaches_the_ros_publisher() -> None:
    receiver, factory = _start_bridge()
    payload = {"timestamp_ms": 1, "frame_id": "web_joy", "axes": [0, 1]}

    receiver.dispatch(json.dumps({"stream": "joy", "payload": payload}))
    receiver.dispatch(json.dumps({"stream": "joy", "payload": payload}).encode())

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
def test_bad_or_disabled_messages_are_ignored(message: Any) -> None:
    receiver, factory = _start_bridge()

    receiver.dispatch(message)

    assert factory.publishers["/joy"].messages == []


def test_pairing_codes() -> None:
    first, second = generate_pairing_code(), generate_pairing_code()
    assert first != second
    room, secret = parse_pairing_code(first)
    assert ROOM_PATTERN.fullmatch(room)
    assert len(secret) == 26
    for bad in (room, f"{room}.short", f"short.{secret}", f"{first}.x"):
        with pytest.raises(ValueError) as error:
            parse_pairing_code(bad)
        assert secret not in str(error.value)
    with pytest.raises(ValueError):
        SignalingClient("file:///tmp", first)


def test_sdp_mac() -> None:
    sdp = "v=0\r\na=fingerprint:sha-256 AA\r\n"
    secret = "abcdefghjkmnpqrstuvwxyz234"
    mac = sign_sdp(secret, "offer", sdp)
    # The same construction as the browser's (tests/signaling.test.ts).
    assert mac == hmac.new(
        secret.encode(), f"offer\n{sdp}".encode(), hashlib.sha256
    ).hexdigest()
    assert verify_sdp(secret, "offer", sdp, mac)
    assert not verify_sdp(secret, "offer", sdp.replace("AA", "BB"), mac)
    assert not verify_sdp(secret.replace("a", "z"), "offer", sdp, mac)
    assert not verify_sdp(secret, "answer", sdp, mac)
    for bad in (None, 1, "", "é" * 64):
        assert not verify_sdp(secret, "offer", sdp, bad)


def test_only_authentic_new_offers_are_accepted() -> None:
    code = generate_pairing_code()
    secret = parse_pairing_code(code)[1]
    client = SignalingClient("http://localhost:1", code)
    offer = {"id": "abc", "sdp": "v=0\r\n", "mac": sign_sdp(secret, "offer", "v=0\r\n")}
    sent: list[Any] = []

    def request(kind: str, body: Any = None) -> Any:
        if body is None:
            return dict(offer)
        sent.append(body)

    client._request = request  # type: ignore[method-assign]

    assert client.take_offer() == offer
    with pytest.raises(ValueError, match="replayed"):
        client.take_offer()
    offer["sdp"] = "v=0\r\nchanged"
    with pytest.raises(ValueError, match="wrong pairing secret"):
        client.take_offer()
    client.post_answer("abc", "v=0")
    assert sent == [{"id": "abc", "sdp": "v=0", "mac": sign_sdp(secret, "answer", "v=0")}]


def test_poll_interval_adapts_to_the_connection() -> None:
    receiver, _ = _start_bridge()

    receiver._fast_until = 1000.0
    assert receiver.poll_interval(999.0) == 3.0
    assert receiver.poll_interval(1001.0) == 10.0
    receiver._set_connected(True)
    assert receiver.poll_interval(999.0) == 30.0
    receiver._set_connected(False)
    # A disconnect opens a new fast window.
    assert receiver.poll_interval(receiver._fast_until - 299) == 3.0


def test_disconnect_wakes_the_poll_loop() -> None:
    receiver, _ = _start_bridge()

    async def run() -> None:
        receiver._wake = asyncio.Event()
        receiver._connected = True
        pause = asyncio.ensure_future(receiver._pause())
        await asyncio.sleep(0)
        receiver._set_connected(False)
        await asyncio.wait_for(pause, timeout=1)

    asyncio.run(run())
