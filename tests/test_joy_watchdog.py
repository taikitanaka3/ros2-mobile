"""A joystick that goes silent while deflected must not stay deflected in ROS."""

import asyncio
import json
import time
from typing import Any

import pytest
from fakes import FakePublisherFactory

from ros2mobile_bridge.cli import build_parser, run
from ros2mobile_bridge.joy_watchdog import JoyWatchdog
from ros2mobile_bridge.local_signaling import LocalWebRtcReceiver, generate_key
from ros2mobile_bridge.node import BridgeNode

HELD = {
    "timestamp_ms": 1000,
    "frame_id": "web_joy",
    "axes": [0.0, 1.0, 0.0, 0.0],
    "buttons": [1, 0, 0, 0],
}
REST = {**HELD, "axes": [0.0] * 4, "buttons": [0] * 4}


def _bridge(**options: Any) -> tuple[LocalWebRtcReceiver, list[Any]]:
    factory = FakePublisherFactory()
    node = BridgeNode(factory, {"joy": "/joy"}, **options)
    receiver = LocalWebRtcReceiver(
        node.handle,
        generate_key(),
        on_disconnect=node.release,
        host="127.0.0.1",
        port=0,
    )
    return receiver, factory.publishers["/joy"].messages


def _sender_ms() -> int:
    """A sender's clock, far from the host's, that keeps running."""
    return 1000 + int(time.monotonic() * 1000)


async def _send(
    receiver: LocalWebRtcReceiver, payload: Any, count: int = 4, hz: float = 20
) -> None:
    for index in range(count):
        if index:
            await asyncio.sleep(1 / hz)
        stamped = {**payload, "timestamp_ms": _sender_ms()}
        receiver.dispatch(json.dumps({"stream": "joy", "payload": stamped}))


def test_silence_releases_the_joystick() -> None:
    receiver, messages = _bridge()

    async def run() -> None:
        await _send(receiver, HELD)
        await asyncio.sleep(0.8)

    asyncio.run(run())
    assert len(messages) == 5
    assert messages[-1]["axes"] == [0.0] * 4
    assert messages[-1]["buttons"] == [0] * 4


def test_closing_the_connection_releases_the_joystick() -> None:
    receiver, messages = _bridge()

    async def run() -> None:
        await _send(receiver, HELD)
        await receiver._close_peer()  # also what a replacing offer does first

    asyncio.run(run())
    assert len(messages) == 5
    assert messages[-1]["axes"] == [0.0] * 4

def test_release_keeps_the_shape_and_moves_time_forward_once() -> None:
    receiver, messages = _bridge(joy_timeout_s=0.1)

    async def run() -> None:
        # A sender clock far from the host's.
        await _send(receiver, {**HELD, "axes": [0.5, -1.0], "buttons": [0, 1]})
        await asyncio.sleep(0.5)
        await receiver._close_peer()

    asyncio.run(run())
    assert len(messages) == 5
    held, released = messages[-2:]
    assert released["axes"] == [0.0, 0.0]
    assert released["buttons"] == [0, 0]
    assert released["header"]["frame_id"] == "web_joy"
    assert 100 <= released["header"]["stamp_ms"] - held["header"]["stamp_ms"] < 1000


@pytest.mark.parametrize(
    "payload",
    [REST, {k: v for k, v in REST.items() if k != "buttons"}],
    ids=["with-buttons", "axes-only"],
)
def test_a_resting_joystick_adds_nothing(payload: Any) -> None:
    receiver, messages = _bridge(joy_timeout_s=0.1)

    async def run() -> None:
        await _send(receiver, HELD)
        await _send(receiver, payload)
        await asyncio.sleep(0.4)
        await receiver._close_peer()

    asyncio.run(run())
    assert len(messages) == 8


@pytest.mark.parametrize(
    "bad",
    [
        {**REST, "axes": [0.0]},
        {**REST, "frame_id": " x"},
        {**REST, "timestamp_ms": -1},
        {**REST, "axes": [10**400, 0]},
    ],
)
def test_an_invalid_payload_neither_releases_nor_postpones(bad: Any) -> None:
    receiver, messages = _bridge(joy_timeout_s=0.3)

    async def run() -> None:
        await _send(receiver, HELD)
        for _ in range(10):  # 0.5 s of nothing but rejected messages
            await asyncio.sleep(0.05)
            receiver.dispatch(json.dumps({"stream": "joy", "payload": bad}))
        assert len(messages) == 5
        assert messages[-1]["axes"] == [0.0] * 4

    asyncio.run(run())


@pytest.mark.parametrize("hz", [2, 1])
def test_a_slow_sender_is_not_cut_off(hz: int) -> None:
    receiver, messages = _bridge()

    async def run() -> None:
        await _send(receiver, HELD, count=4, hz=hz)
        await asyncio.sleep(1 / hz)
        assert len(messages) == 4
        await receiver._close_peer()

    asyncio.run(run())
    assert len(messages) == 5


def test_wait_follows_the_message_rate(monkeypatch: pytest.MonkeyPatch) -> None:
    now = [0.0]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    watchdog = JoyWatchdog(lambda payload: None)

    def feed(*gaps: float) -> float:
        for gap in gaps:
            now[0] += gap
            watchdog.feed(HELD)
        return watchdog.timeout()

    assert feed(0.0) == 3.0  # rate unknown
    assert feed(0.05, 0.05) == 0.5
    assert feed(0.0, 2.0) == 0.5  # one burst or stall does not move it
    assert feed(1.0, 1.0, 1.0) == 3.0
    assert feed(0.5, 0.5, 0.5) == 1.5
    assert feed(60.0) == 3.0  # after a pause, learned again


def test_zero_disables_the_release() -> None:
    receiver, messages = _bridge(joy_timeout_s=0)

    async def run() -> None:
        await _send(receiver, HELD)
        await receiver._close_peer()

    asyncio.run(run())
    assert len(messages) == 4


@pytest.mark.parametrize("value", ["-1", "nan", "inf"])
def test_cli_joy_timeout(value: str) -> None:
    assert build_parser().parse_args([]).joy_timeout == 0.5
    with pytest.raises(SystemExit):
        run(["--joy-timeout", value])


def test_data_channel_release() -> None:
    """Over real peers: silence, replacement by a new offer, then closing."""
    aiortc = pytest.importorskip("aiortc")

    async def connect(receiver: LocalWebRtcReceiver) -> tuple[Any, Any]:
        peer = aiortc.RTCPeerConnection(aiortc.RTCConfiguration(iceServers=[]))
        channel = peer.createDataChannel("sensors", ordered=False, maxRetransmits=0)
        opened = asyncio.Event()
        channel.on("open", opened.set)
        await peer.setLocalDescription(await peer.createOffer())
        answer = await receiver._create_answer(peer.localDescription.sdp)
        assert "a=max-message-size:262144" in answer  # room for a camera frame
        await peer.setRemoteDescription(aiortc.RTCSessionDescription(answer, "answer"))
        await asyncio.wait_for(opened.wait(), 10)
        return peer, channel

    async def until(messages: list[Any], count: int) -> None:
        for _ in range(100):
            if len(messages) >= count:
                return
            await asyncio.sleep(0.05)
        pytest.fail(f"expected {count} messages, got {len(messages)}")

    receiver, messages = _bridge()

    async def hold(channel: Any) -> None:
        start = len(messages)
        for index in range(4):
            payload = {**HELD, "timestamp_ms": _sender_ms()}
            channel.send(json.dumps({"stream": "joy", "payload": payload}))
            await until(messages, start + index + 1)

    async def run() -> None:
        peers = []
        try:
            peer, channel = await connect(receiver)
            peers.append(peer)
            await hold(channel)
            await until(messages, 5)  # silence
            await hold(channel)
            peer, channel = await connect(receiver)  # replacement
            peers.append(peer)
            assert len(messages) == 10
            await hold(channel)
            assert messages[-1]["axes"] == HELD["axes"]
            await peer.close()
            await until(messages, 15)
            await asyncio.sleep(0.7)
            assert len(messages) == 15
            assert [messages[i]["axes"] for i in (4, 9, 14)] == [[0.0] * 4] * 3
        finally:
            await receiver._close_peer()
            for peer in peers:
                await peer.close()

    try:
        asyncio.run(run())
    finally:
        receiver.close()
