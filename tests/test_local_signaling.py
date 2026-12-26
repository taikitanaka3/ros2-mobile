import json
import urllib.error
import urllib.request
from typing import Any

import pytest

from ros2mobile_bridge.local_signaling import (
    MAX_BODY_BYTES,
    MAX_FAILURES_PER_WINDOW,
    LocalWebRtcReceiver,
    RateLimiter,
    generate_key,
)
from ros2mobile_bridge.webrtc import sign_sdp, verify_sdp

KEY = generate_key()
SDP = "v=0\r\na=fingerprint:sha-256 AA\r\n"
OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


@pytest.fixture
def server(monkeypatch: pytest.MonkeyPatch) -> Any:
    receiver = LocalWebRtcReceiver(
        lambda stream, payload: None, KEY, host="127.0.0.1", port=0
    )

    async def answer(sdp: str) -> str:
        return "v=0\r\nanswer"

    monkeypatch.setattr(receiver, "_create_answer", answer)
    receiver.start()
    yield receiver
    receiver.close()


def _call(server: Any, path: str, body: Any = None, method: str | None = None) -> Any:
    request = urllib.request.Request(
        f"http://127.0.0.1:{server.port}{path}",
        data=body if body is None or isinstance(body, bytes) else json.dumps(body).encode(),
        headers={"Origin": "https://app.example", "Content-Type": "application/json"},
        method=method,
    )
    try:
        with OPENER.open(request, timeout=5) as response:
            return response.status, response.headers, response.read()
    except urllib.error.HTTPError as error:
        return error.code, error.headers, error.read()


def _offer(sdp: str = SDP, key: str = KEY) -> dict[str, str]:
    return {"sdp": sdp, "mac": sign_sdp(key, "offer", sdp)}


def test_preflight(server: Any) -> None:
    status, headers, _ = _call(server, "/offer", method="OPTIONS")
    assert status == 204
    assert headers["Access-Control-Allow-Origin"] == "*"
    assert headers["Access-Control-Allow-Headers"] == "content-type"
    assert headers["Access-Control-Allow-Private-Network"] == "true"
    assert _call(server, "/other", {})[0] == 404


def test_restricted_origin(server: Any) -> None:
    server.allow_origin = "https://other.example"
    headers = _call(server, "/offer", method="OPTIONS")[1]
    assert headers["Access-Control-Allow-Origin"] is None


def test_authentic_offer_gets_an_authentic_answer(server: Any) -> None:
    status, _, body = _call(server, "/offer", _offer())
    answer = json.loads(body)
    assert status == 200
    assert verify_sdp(KEY, "answer", answer["sdp"], answer["mac"])
    assert _call(server, "/offer", _offer())[0] == 409  # replay


def test_bad_offers_are_refused(server: Any) -> None:
    assert _call(server, "/offer", _offer(key=generate_key()))[0] == 403
    assert _call(server, "/offer", {**_offer(), "sdp": SDP.replace("AA", "BB")})[0] == 403
    assert _call(server, "/offer", b"not json")[0] == 400
    read: Any = lambda _: pytest.fail("an oversized body must not be read")
    assert server.handle_offer("c", str(MAX_BODY_BYTES + 1), read)[0] == 413


def test_repeated_failures_are_limited(server: Any) -> None:
    wrong = _offer(key=generate_key())
    for _ in range(MAX_FAILURES_PER_WINDOW):
        assert _call(server, "/offer", wrong)[0] == 403
    status, headers, _ = _call(server, "/offer", wrong)
    assert status == 429
    assert int(headers["Retry-After"]) > 0
    assert _call(server, "/offer", _offer())[0] == 200


def test_rate_window_resets() -> None:
    limiter = RateLimiter()
    for _ in range(MAX_FAILURES_PER_WINDOW):
        limiter.failed("a", 0.0)
    assert limiter.failed("a", 1.0) is not None
    assert limiter.failed("b", 1.0) is None
    assert limiter.admit("a", 1.0) is None  # failures do not use up offers
    assert limiter.failed("a", 61.0) is None


def test_short_key_is_rejected() -> None:
    with pytest.raises(ValueError):
        LocalWebRtcReceiver(lambda stream, payload: None, "short", host="127.0.0.1", port=0)
