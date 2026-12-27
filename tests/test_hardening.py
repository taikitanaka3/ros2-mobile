"""Abuse from the LAN, from other web pages and from the sender itself."""

import asyncio
import json
import socket
import time
from typing import Any

import pytest
from fakes import FakePublisherFactory
from test_local_signaling import KEY, _call, _offer, server  # noqa: F401 (fixture)

from ros2mobile_bridge import cli, local_signaling
from ros2mobile_bridge.local_signaling import LocalWebRtcReceiver, generate_key
from ros2mobile_bridge.node import BridgeNode

# -- slow connections -------------------------------------------------------


def _open(port: int, data: bytes = b"P") -> socket.socket:
    connection = socket.create_connection(("127.0.0.1", port), timeout=5)
    connection.sendall(data)
    return connection


def _closed(connection: socket.socket, wait: float = 0.3) -> bool:
    connection.settimeout(wait)
    try:
        return connection.recv(1) == b""
    except socket.timeout:
        return False
    except OSError:
        return True


def test_slow_connections_are_capped(server: Any) -> None:
    connections = []
    try:
        for _ in range(40):
            connections.append(_open(server.port))
        time.sleep(0.3)
        held = sum(not _closed(c, 0.01) for c in connections)
        assert held <= 16
    finally:
        for connection in connections:
            connection.close()
    time.sleep(0.3)
    assert _call(server, "/offer", _offer())[0] == 200  # slots are given back


@pytest.mark.parametrize(
    "start",
    [b"P", b"POST /offer HTTP/1.1\r\nContent-Type: application/json\r\nContent-Length: 500\r\n\r\n"],
    ids=["request-line", "body"],
)
def test_a_trickled_request_hits_a_deadline(
    server: Any, monkeypatch: pytest.MonkeyPatch, start: bytes
) -> None:
    monkeypatch.setattr(local_signaling, "REQUEST_DEADLINE_S", 0.5, raising=False)
    connection = _open(server.port, start)
    began = time.monotonic()
    try:
        while time.monotonic() - began < 3:
            if _closed(connection, 0.1):
                break
            try:
                connection.sendall(b"x")  # never idle long enough for recv to time out
            except OSError:
                break
        assert time.monotonic() - began < 1.5
    finally:
        connection.close()


def test_the_deadline_leaves_answering_alone(
    server: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    async def slow(sdp: str) -> str:
        await asyncio.sleep(0.8)
        return "v=0\r\nanswer"

    monkeypatch.setattr(local_signaling, "REQUEST_DEADLINE_S", 0.3, raising=False)
    monkeypatch.setattr(server, "_create_answer", slow)
    assert _call(server, "/offer", _offer())[0] == 200


# -- other web pages --------------------------------------------------------


def _post(server: Any, body: Any, **headers: str) -> int:
    data = json.dumps(body).encode()
    base = {"Content-Type": "application/json", "Content-Length": str(len(data))}
    base.update({k.replace("_", "-"): v for k, v in headers.items()})
    connection = _open(
        server.port,
        b"POST /offer HTTP/1.1\r\n"
        + "".join(f"{k}: {v}\r\n" for k, v in base.items() if v).encode()
        + b"\r\n"
        + data,
    )
    with connection, connection.makefile("rb") as reply:
        return int(reply.readline().split()[1])


def test_only_json_is_accepted_and_others_are_not_counted(server: Any) -> None:
    for content_type in ("text/plain", "application/x-www-form-urlencoded", ""):
        for _ in range(15):
            assert _post(server, {}, Content_Type=content_type) == 415
    assert _post(server, _offer(), Content_Type="application/json; charset=utf-8") == 200


@pytest.mark.parametrize("junk", [{}, _offer(key=generate_key())], ids=["empty", "wrong-key"])
def test_a_valid_offer_survives_any_number_of_failures(server: Any, junk: Any) -> None:
    codes = [_post(server, junk) for _ in range(40)]
    assert set(codes) <= {400, 403, 429}
    assert _post(server, _offer()) == 200


def test_wrong_keys_are_still_limited(server: Any) -> None:
    wrong = _offer(key=generate_key())
    codes = [_post(server, wrong) for _ in range(15)]
    assert codes[:10] == [403] * 10 and codes[-1] == 429


def test_foreign_origins_are_refused_before_counting(server: Any) -> None:
    server.allow_origin = "https://app.example"
    for _ in range(40):
        assert _post(server, _offer(key=generate_key()), Origin="https://evil.example") == 403
    assert _post(server, _offer(), Origin="null") == 403
    assert _post(server, _offer(key=generate_key()), Origin="https://app.example") == 403
    assert _post(server, _offer(), Origin="https://app.example") == 200
    assert _post(server, _offer("v=0\r\nsecond")) == 200  # no Origin: not a browser page


@pytest.mark.parametrize(
    "argv, expected",
    [
        ([], "*"),
        (["--app-url", "https://App.Example:443/path/"], "https://app.example"),
        (["--app-url", "http://localhost:3000"], "http://localhost:3000"),
        (["--app-url", "https://a.example", "--allow-origin", "*"], "*"),
        (["--allow-origin", "https://b.example/"], "https://b.example"),
    ],
)
def test_allowed_origin_follows_the_app_url(argv: list[str], expected: str) -> None:
    args = cli.build_parser().parse_args([*argv, "--signal-port", "0", "--signal-host", "127.0.0.1"])
    receiver = cli._create_local_receiver(args, BridgeNode(FakePublisherFactory()))
    try:
        assert receiver.allow_origin == expected
    finally:
        receiver._server.server_close()


# -- QoS from the sender ----------------------------------------------------


def test_messages_cannot_create_publishers() -> None:
    factory = FakePublisherFactory()
    node = BridgeNode(factory, {"joy": "/joy", "camera": "/cam"})
    camera = {"timestamp_ms": 1, "frame_id": "c", "encoding": "jpeg", "width": 1,
              "height": 1, "data_base64": "AAAAAAAA"}
    joy = {"timestamp_ms": 1, "frame_id": "j", "axes": [0, 0]}
    overrides = [{"queue_depth": i} for i in range(1, 500)] + [
        {"qos_profile": "best_effort"},
        {"qos_profile": 5, "queue_depth": "many"},  # ignored, not an error
    ]
    for override in overrides:
        node.handle("joy", {**joy, **override})
        node.handle("camera", {**camera, **override})

    assert [c[2:] for c in factory.created] == [("reliable", 10)] * 2
    assert [len(p.messages) for p in factory.publishers.values()] == [501, 501]


# -- replayed offers --------------------------------------------------------


def test_an_offer_that_never_connects_leaves_the_connection_alone() -> None:
    aiortc = pytest.importorskip("aiortc")
    received: list[str] = []
    released: list[int] = []
    receiver = LocalWebRtcReceiver(
        lambda stream, payload: received.append(stream),
        KEY,
        on_disconnect=lambda: released.append(1),
        host="127.0.0.1",
        port=0,
    )

    async def offer() -> tuple[Any, Any]:
        peer = aiortc.RTCPeerConnection(aiortc.RTCConfiguration(iceServers=[]))
        channel = peer.createDataChannel("sensors", ordered=False, maxRetransmits=0)
        await peer.setLocalDescription(await peer.createOffer())
        return peer, channel

    async def run() -> None:
        peer, channel = await offer()
        gone, _ = await offer()  # as if sniffed: its sender no longer exists
        sdp = gone.localDescription.sdp
        await gone.close()
        opened = asyncio.Event()
        channel.on("open", opened.set)
        try:
            answer = await receiver._create_answer(peer.localDescription.sdp)
            await peer.setRemoteDescription(aiortc.RTCSessionDescription(answer, "answer"))
            await asyncio.wait_for(opened.wait(), 10)
            released.clear()
            await receiver._create_answer(sdp)
            await receiver._create_answer(sdp)
            channel.send(json.dumps({"stream": "joy", "payload": {}}))
            for _ in range(100):
                if received:
                    break
                await asyncio.sleep(0.05)
            assert received == ["joy"]
            assert released == []
        finally:
            await receiver._close_peer()
            await peer.close()

    try:
        asyncio.run(run())
    finally:
        receiver.close()
