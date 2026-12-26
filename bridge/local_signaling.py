"""Signaling served by the bridge itself, so nothing leaves the local network.

``POST /offer`` takes ``{"sdp", "mac"}`` and responds with the answer in the same
form. It is reachable from the LAN, so every offer must carry a valid HMAC.
"""

from __future__ import annotations

import asyncio
import json
import logging
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Iterable

from .joy_watchdog import DEFAULT_JOY_TIMEOUT_S
from .node import StreamBinding
from .webrtc import (
    SECRET_LENGTH,
    SECRET_PATTERN,
    OfferGuard,
    ReplayedOffer,
    WebRtcSubscriber,
    WrongKey,
    random_code,
    sign_sdp,
)

DEFAULT_SIGNAL_HOST = "0.0.0.0"
DEFAULT_SIGNAL_PORT = 8787
MAX_BODY_BYTES = 64 * 1024
# Per client address and minute.
MAX_OFFERS_PER_WINDOW = 30
MAX_FAILURES_PER_WINDOW = 10
RATE_WINDOW_S = 60.0
_MAX_TRACKED_CLIENTS = 1000
_ANSWER_TIMEOUT_S = 20.0
_SOCKET_TIMEOUT_S = 10.0


def generate_key() -> str:
    return random_code(SECRET_LENGTH)


def lan_addresses() -> list[str]:
    """IPv4 addresses a phone might reach, container bridges listed last."""
    try:
        import ifaddr  # installed with aiortc
    except ImportError:
        return []
    found: list[tuple[bool, str]] = []
    for adapter in ifaddr.get_adapters():
        virtual = adapter.nice_name.startswith(("docker", "br-", "veth", "virbr"))
        for ip in adapter.ips:
            if ip.is_IPv4 and not str(ip.ip).startswith(("127.", "169.254.")):
                found.append((virtual, str(ip.ip)))
    return [address for _, address in sorted(found, key=lambda item: item[0])]


class RateLimiter:
    """Fixed-window counters per client."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._windows: dict[str, list[float]] = {}  # client -> [start, offers, failures]

    def _window(self, client: str, now: float) -> list[float]:
        window = self._windows.get(client)
        if window is None or now - window[0] >= RATE_WINDOW_S:
            if len(self._windows) >= _MAX_TRACKED_CLIENTS:
                self._windows.clear()
            window = self._windows[client] = [now, 0, 0]
        return window

    def admit(self, client: str, now: float) -> int | None:
        """Count an offer. Returns seconds to wait when over a limit."""
        with self._lock:
            window = self._window(client, now)
            window[1] += 1
            if window[1] > MAX_OFFERS_PER_WINDOW or window[2] >= MAX_FAILURES_PER_WINDOW:
                return max(1, int(window[0] + RATE_WINDOW_S - now) + 1)
            return None

    def failed(self, client: str, now: float) -> None:
        with self._lock:
            self._window(client, now)[2] += 1


class _Server(ThreadingHTTPServer):
    daemon_threads = True
    subscriber: "LocalWebRtcSubscriber"


class _Server6(_Server):
    address_family = socket.AF_INET6


class _Handler(BaseHTTPRequestHandler):
    server: _Server
    server_version = "ros2mobile-bridge"
    sys_version = ""
    timeout = _SOCKET_TIMEOUT_S

    def log_message(self, format: str, *args: Any) -> None:
        self.server.subscriber._logger.debug("HTTP " + format, *args)

    def _reply(
        self, status: int, body: Any = None, headers: dict[str, str] | None = None
    ) -> None:
        data = b"" if body is None else json.dumps(body).encode("utf-8")
        self.send_response(status)
        allowed = self.server.subscriber.allow_origin
        if allowed == "*" or self.headers.get("Origin") == allowed:
            self.send_header("Access-Control-Allow-Origin", allowed)
            self.send_header("Access-Control-Allow-Methods", "POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "content-type")
            # Older Chrome (Private Network Access) asks for this on preflight.
            self.send_header("Access-Control-Allow-Private-Network", "true")
        self.send_header("Vary", "Origin")
        self.send_header("Cache-Control", "no-store")
        if data:
            self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        for name, value in (headers or {}).items():
            self.send_header(name, value)
        self.end_headers()
        self.wfile.write(data)

    def do_OPTIONS(self) -> None:  # noqa: N802 (http.server naming)
        self._reply(204)

    def do_POST(self) -> None:  # noqa: N802
        if self.path != "/offer":
            self._reply(404, {"error": "Not found"})
            return
        status, body, headers = self.server.subscriber.handle_offer(
            self.client_address[0], self.headers.get("Content-Length"), self.rfile.read
        )
        self._reply(status, body, headers)


class LocalWebRtcSubscriber(WebRtcSubscriber):
    """WebRTC source whose offers arrive on its own HTTP server.

    The port is bound on construction, so a port in use fails at startup.
    """

    def __init__(
        self,
        bindings: Iterable[StreamBinding],
        key: str,
        *,
        host: str = DEFAULT_SIGNAL_HOST,
        port: int = DEFAULT_SIGNAL_PORT,
        allow_origin: str = "*",
        ice_servers: Any = (),
        logger: logging.Logger | None = None,
        joy_timeout_s: float = DEFAULT_JOY_TIMEOUT_S,
    ) -> None:
        if not SECRET_PATTERN.fullmatch(key):
            raise ValueError("key must be 26-128 letters and digits")
        super().__init__(
            bindings,
            ice_servers=ice_servers,
            logger=logger,
            joy_timeout_s=joy_timeout_s,
        )
        self.allow_origin = allow_origin
        self._key = key
        self._limiter = RateLimiter()
        self._guard = OfferGuard(key)
        # Offers arrive on separate HTTP threads; answer one at a time.
        self._offer_lock = threading.Lock()
        server_class = _Server6 if ":" in host else _Server
        self._server = server_class((host, port), _Handler)
        self._server.subscriber = self
        self.port: int = self._server.server_address[1]

    async def serve(self) -> None:
        thread = threading.Thread(
            target=self._server.serve_forever, name="webrtc-signaling", daemon=True
        )
        thread.start()
        try:
            await asyncio.Event().wait()  # until cancelled
        finally:
            await asyncio.to_thread(self._server.shutdown)
            await self._close_peer()

    def close(self) -> None:
        super().close()
        self._server.server_close()

    def handle_offer(
        self, client: str, content_length: str | None, read: Any
    ) -> tuple[int, Any, dict[str, str]]:
        """Return status, JSON body and extra headers for one ``POST /offer``."""
        now = time.monotonic()
        wait = self._limiter.admit(client, now)
        if wait is not None:
            return 429, {"error": "Too many attempts"}, {"Retry-After": str(wait)}
        try:
            length = int(content_length or "")
        except ValueError:
            return 411, {"error": "Content-Length required"}, {}
        if not 0 < length <= MAX_BODY_BYTES:
            return 413, {"error": "Body too large or empty"}, {}
        try:
            offer = json.loads(read(length))
            sdp, mac = offer["sdp"], offer["mac"]
            if not isinstance(sdp, str) or not sdp.startswith("v=0"):
                raise ValueError("not an SDP")
            sdp.encode("utf-8")  # lone surrogates cannot be signed
        except (ValueError, TypeError, KeyError, RecursionError):
            return 400, {"error": "Expected a JSON body with sdp and mac"}, {}
        try:
            self._guard.check(sdp, mac)
        except WrongKey:
            self._limiter.failed(client, now)
            self._warn(f"Rejected an offer with a wrong key from {client}")
            return 403, {"error": "Wrong key"}, {}
        except ReplayedOffer:
            return 409, {"error": "Offer was already used"}, {}
        if self._loop is None:
            return 503, {"error": "Not ready"}, {}
        with self._offer_lock:
            future = asyncio.run_coroutine_threadsafe(
                self._create_answer(sdp), self._loop
            )
            try:
                answer = future.result(timeout=_ANSWER_TIMEOUT_S)
            except Exception as exc:
                future.cancel()
                self._warn(f"WebRTC connection failed: {exc!r}")
                return 500, {"error": "Could not answer the offer"}, {}
        return 200, {"sdp": answer, "mac": sign_sdp(self._key, "answer", answer)}, {}
