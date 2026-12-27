"""A replaced client is told so, to stop it from reconnecting and taking over again."""

import asyncio
import gc
import json
import weakref
from typing import Any

import pytest

from ros2mobile_bridge.local_signaling import LocalWebRtcReceiver, generate_key

aiortc = pytest.importorskip("aiortc")

REPLACED = '{"type":"replaced"}'
LATE = json.dumps({"stream": "joy", "payload": {"from": "old"}})


class Client:
    """An aiortc stand-in for the web client."""

    def __init__(self) -> None:
        self.peer = aiortc.RTCPeerConnection(aiortc.RTCConfiguration(iceServers=[]))
        self.channels = {
            label: self.peer.createDataChannel(label, ordered=False, maxRetransmits=0)
            for label in ("sensors", "camera")
        }
        self.got: list[tuple[str, Any]] = []
        for label, channel in self.channels.items():
            channel.on("message", lambda m, label=label: self.got.append((label, m)))

    async def connect(self, receiver: LocalWebRtcReceiver) -> None:
        await self.peer.setLocalDescription(await self.peer.createOffer())
        answer = await receiver._create_answer(self.peer.localDescription.sdp)
        await self.peer.setRemoteDescription(aiortc.RTCSessionDescription(answer, "answer"))
        await until(lambda: all(c.readyState == "open" for c in self.channels.values()))


async def until(condition: Any, timeout: float = 10) -> None:
    for _ in range(int(timeout / 0.02)):
        if condition():
            return
        await asyncio.sleep(0.02)
    pytest.fail("timed out")


def run(scenario: Any) -> None:
    received: list[Any] = []
    released: list[int] = []
    receiver = LocalWebRtcReceiver(
        lambda stream, payload: received.append(payload),
        generate_key(),
        on_disconnect=lambda: released.append(1),
        host="127.0.0.1",
        port=0,
    )
    async def main() -> None:
        clients = [Client(), Client()]  # aiortc wants the running loop
        try:
            await scenario(receiver, *clients, received, released)
        finally:
            await receiver._close_peer()
            for client in clients:
                await client.peer.close()

    try:
        asyncio.run(main())
    finally:
        receiver.close()


def test_the_replaced_client_is_told_once_and_closed_after_a_grace() -> None:
    async def scenario(receiver, old, new, received, released) -> None:
        await old.connect(receiver)
        host_side = receiver._peer
        # Sent within the grace, so it must not count.
        old.channels["sensors"].on("message", lambda m: old.channels["sensors"].send(LATE))
        released.clear()
        await new.connect(receiver)
        assert released  # the joystick is not held back by the grace
        await until(lambda: old.got)
        await asyncio.sleep(0.1)
        assert host_side.connectionState != "closed"
        await until(lambda: host_side.connectionState == "closed", 2)
        assert old.got == [("sensors", REPLACED)]
        assert new.got == []
        assert received == []

    run(scenario)


def test_a_client_that_went_away_does_not_hold_up_the_next() -> None:
    async def scenario(receiver, old, new, received, released) -> None:
        await old.connect(receiver)
        await old.peer.close()  # a reloaded page: the old one is gone
        await new.connect(receiver)
        new.channels["sensors"].send(LATE)
        await until(lambda: received)
        assert new.got == []

    run(scenario)


def test_a_closed_connection_is_freed() -> None:
    async def scenario(receiver, old, new, received, released) -> None:
        await old.connect(receiver)
        host_side = weakref.ref(receiver._peer)
        await old.peer.close()
        await new.connect(receiver)

        def freed() -> bool:
            gc.collect()
            return host_side() is None

        await until(freed)

    run(scenario)


def test_the_bridge_stopping_says_nothing() -> None:
    async def scenario(receiver, old, new, received, released) -> None:
        await old.connect(receiver)
        await receiver._close_peer()
        await asyncio.sleep(0.5)
        assert old.got == []

    run(scenario)


def test_stopping_during_the_grace_still_closes_the_old_connection() -> None:
    async def scenario(receiver, old, new, received, released) -> None:
        await old.connect(receiver)
        host_side = receiver._peer
        await new.connect(receiver)
        await receiver._close_peer()
        assert host_side.connectionState == "closed"
        assert new.got == []

    run(scenario)


@pytest.mark.parametrize(
    "state, send_error, sent",
    [("failed", None, 0), ("closed", None, 0), ("connected", ValueError("gone"), 1)],
)
def test_retiring_a_broken_connection(state: str, send_error: Any, sent: int) -> None:
    calls: list[str] = []

    class Channel:
        readyState = "open"

        def send(self, message: str) -> None:
            calls.append("send")
            if send_error:
                raise send_error

    class Peer:
        connectionState = state

        async def close(self) -> None:
            calls.append("close")

    receiver = LocalWebRtcReceiver(lambda *_: None, generate_key(), host="127.0.0.1", port=0)
    peer = Peer()
    receiver._sensors[peer] = Channel()
    try:
        asyncio.run(receiver._retire(peer))
    finally:
        receiver.close()
    assert calls == ["send"] * sent + ["close"]
