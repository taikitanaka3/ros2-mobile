"""A joystick that goes silent while deflected must not stay deflected in ROS."""

import asyncio
import json
import time
from typing import Any

import pytest
from fakes import FakePublisherFactory

from bridge.cli import build_parser, run
from bridge.joy_watchdog import JoyWatchdog
from bridge.local_signaling import LocalWebRtcSubscriber, generate_key
from bridge.node import BridgeNode, StreamBinding

HELD = {
    "timestamp_ms": 1000,
    "frame_id": "web_joy",
    "axes": [0.0, 1.0, 0.0, 0.0],
    "buttons": [1, 0, 0, 0],
}
REST = {**HELD, "axes": [0.0] * 4, "buttons": [0] * 4}


def _bridge(**options: Any) -> tuple[LocalWebRtcSubscriber, list[Any]]:
    bindings = [StreamBinding("joy", "joy", "/joy")]
    subscriber = LocalWebRtcSubscriber(
        bindings, generate_key(), host="127.0.0.1", port=0, **options
    )
    factory = FakePublisherFactory()
    BridgeNode(subscriber, factory, bindings).start()
    return subscriber, factory.publishers["/joy"].messages


async def _send(
    subscriber: LocalWebRtcSubscriber, payload: Any, count: int = 4, hz: float = 20
) -> None:
    for index in range(count):
        if index:
            await asyncio.sleep(1 / hz)
        stamped = {**payload, "timestamp_ms": 1000 + int(index * 1000 / hz)}
        subscriber.dispatch(json.dumps({"stream": "joy", "payload": stamped}))


def test_silence_releases_the_joystick() -> None:
    subscriber, messages = _bridge()

    async def run() -> None:
        await _send(subscriber, HELD)
        await asyncio.sleep(0.8)

    asyncio.run(run())
    assert len(messages) == 5
    assert messages[-1]["axes"] == [0.0] * 4
    assert messages[-1]["buttons"] == [0] * 4


def test_closing_the_connection_releases_the_joystick() -> None:
    subscriber, messages = _bridge()

    async def run() -> None:
        await _send(subscriber, HELD)
        await subscriber._close_peer()  # also what a replacing offer does first

    asyncio.run(run())
    assert len(messages) == 5
    assert messages[-1]["axes"] == [0.0] * 4

def test_release_keeps_the_shape_and_moves_time_forward_once() -> None:
    subscriber, messages = _bridge(joy_timeout_s=0.1)

    async def run() -> None:
        # A sender clock far from the host's.
        await _send(subscriber, {**HELD, "axes": [0.5, -1.0], "buttons": [0, 1]})
        await asyncio.sleep(0.5)
        await subscriber._close_peer()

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
    subscriber, messages = _bridge(joy_timeout_s=0.1)

    async def run() -> None:
        await _send(subscriber, HELD)
        await _send(subscriber, payload)
        await asyncio.sleep(0.4)
        await subscriber._close_peer()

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
    subscriber, messages = _bridge(joy_timeout_s=0.3)

    async def run() -> None:
        await _send(subscriber, HELD)
        for _ in range(10):  # 0.5 s of nothing but rejected messages
            await asyncio.sleep(0.05)
            subscriber.dispatch(json.dumps({"stream": "joy", "payload": bad}))
        assert len(messages) == 5
        assert messages[-1]["axes"] == [0.0] * 4

    asyncio.run(run())


@pytest.mark.parametrize("hz", [2, 1])
def test_a_slow_sender_is_not_cut_off(hz: int) -> None:
    subscriber, messages = _bridge()

    async def run() -> None:
        await _send(subscriber, HELD, count=4, hz=hz)
        await asyncio.sleep(1 / hz)
        assert len(messages) == 4
        await subscriber._close_peer()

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
    subscriber, messages = _bridge(joy_timeout_s=0)

    async def run() -> None:
        await _send(subscriber, HELD)
        await subscriber._close_peer()

    asyncio.run(run())
    assert len(messages) == 4


@pytest.mark.parametrize("value", ["-1", "nan", "inf"])
def test_cli_joy_timeout(value: str) -> None:
    assert build_parser().parse_args([]).joy_timeout == 0.5
    with pytest.raises(SystemExit):
        run(["--transport", "webrtc", "--all", "--joy-timeout", value])


def test_data_channel_release() -> None:
    """Over real peers: silence, replacement by a new offer, then closing."""
    aiortc = pytest.importorskip("aiortc")

    async def connect(subscriber: LocalWebRtcSubscriber) -> tuple[Any, Any]:
        peer = aiortc.RTCPeerConnection(aiortc.RTCConfiguration(iceServers=[]))
        channel = peer.createDataChannel("sensors", ordered=False, maxRetransmits=0)
        opened = asyncio.Event()
        channel.on("open", opened.set)
        await peer.setLocalDescription(await peer.createOffer())
        answer = await subscriber._create_answer(peer.localDescription.sdp)
        await peer.setRemoteDescription(aiortc.RTCSessionDescription(answer, "answer"))
        await asyncio.wait_for(opened.wait(), 10)
        return peer, channel

    async def until(messages: list[Any], count: int) -> None:
        for _ in range(100):
            if len(messages) >= count:
                return
            await asyncio.sleep(0.05)
        pytest.fail(f"expected {count} messages, got {len(messages)}")

    subscriber, messages = _bridge()

    async def hold(channel: Any) -> None:
        start = len(messages)
        for index in range(4):
            channel.send(json.dumps({"stream": "joy", "payload": HELD}))
            await until(messages, start + index + 1)

    async def run() -> None:
        peers = []
        try:
            peer, channel = await connect(subscriber)
            peers.append(peer)
            await hold(channel)
            await until(messages, 5)  # silence
            await hold(channel)
            peer, channel = await connect(subscriber)  # replacement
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
            await subscriber._close_peer()
            for peer in peers:
                await peer.close()

    try:
        asyncio.run(run())
    finally:
        subscriber.close()
