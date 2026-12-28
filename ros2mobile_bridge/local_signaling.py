"""Signaling served by the bridge itself, so nothing leaves the local network.

``POST /offer`` takes ``{"sdp", "mac"}`` as ``application/json`` and responds with
the answer in the same form. It is reachable from the LAN, so every offer must
carry a valid HMAC and connections are limited in number and duration.
"""

from __future__ import annotations

import asyncio
import json
import logging
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable

from .webrtc import (
    SECRET_LENGTH,
    SECRET_PATTERN,
    MessageHandler,
    OfferGuard,
    ReplayedOffer,
    WebRtcReceiver,
    WrongKey,
    random_code,
    sign_sdp,
)

DEFAULT_SIGNAL_HOST = "0.0.0.0"
DEFAULT_SIGNAL_PORT = 8787
MAX_BODY_BYTES = 64 * 1024
# Per client address and minute: authentic offers, and everything rejected.
MAX_OFFERS_PER_WINDOW = 30
MAX_FAILURES_PER_WINDOW = 10
RATE_WINDOW_S = 60.0
_MAX_TRACKED_CLIENTS = 1000
_ANSWER_TIMEOUT_S = 20.0
_SOCKET_TIMEOUT_S = 10.0
# The whole request must have arrived by then; answering it takes what it takes.
REQUEST_DEADLINE_S = 10.0
# Connections handled at once; further ones are closed unread.
MAX_CONNECTIONS = 16


def generate_key() -> str:
    return random_code(SECRET_LENGTH)


# Container, virtual machine and VPN interfaces: a phone on the LAN cannot use them.
_VIRTUAL_INTERFACES = (
    "docker",
    "br-",
    "veth",
    "virbr",
    "podman",
    "cni",
    "lxc",
    "lxdbr",
    "vmnet",
    "vboxnet",
    "virtualbox",
    "vmware",
    "vethernet",
    "tailscale",
    "zt",
    "zerotier",
    "wg",
    "wireguard",
    "nordlynx",
    "proton",
    "cscotun",
    "cisco anyconnect",
    "tun",
    "tap",
    "utun",
    "ppp",
)


def _routed_address() -> str | None:
    """This computer's address on the network with the default route."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.connect(("192.0.2.1", 9))  # documentation address; sends nothing
            return probe.getsockname()[0]
    except OSError:
        return None


def lan_addresses() -> list[str]:
    """IPv4 addresses a phone might reach, the most likely one first."""
    try:
        import ifaddr  # installed with aiortc
    except ImportError:
        return []
    routed = _routed_address()
    found: list[tuple[bool, bool, str]] = []
    for adapter in ifaddr.get_adapters():
        virtual = adapter.nice_name.lower().startswith(_VIRTUAL_INTERFACES)
        for ip in adapter.ips:
            address = str(ip.ip)
            if ip.is_IPv4 and not address.startswith(("127.", "169.254.")):
                found.append((virtual, address != routed, address))
    return [address for *_, address in sorted(found, key=lambda item: item[:2])]


class RateLimiter:
    """Fixed-window counters per client.

    Failures are counted apart from offers, so that they never cause an
    authentic offer to be refused.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._windows: dict[str, list[float]] = {}  # client -> [start, offers, failures]

    def _count(self, client: str, now: float, index: int, limit: int) -> int | None:
        with self._lock:
            window = self._windows.get(client)
            if window is None or now - window[0] >= RATE_WINDOW_S:
                if len(self._windows) >= _MAX_TRACKED_CLIENTS:
                    self._windows.clear()
                window = self._windows[client] = [now, 0, 0]
            window[index] += 1
            if window[index] > limit:
                return max(1, int(window[0] + RATE_WINDOW_S - now) + 1)
            return None

    def admit(self, client: str, now: float) -> int | None:
        """Count an authentic offer. Returns seconds to wait when over the limit."""
        return self._count(client, now, 1, MAX_OFFERS_PER_WINDOW)

    def failed(self, client: str, now: float) -> int | None:
        """Count a rejected request. Returns seconds to wait when over the limit."""
        return self._count(client, now, 2, MAX_FAILURES_PER_WINDOW)


class _Server(ThreadingHTTPServer):
    daemon_threads = True
    receiver: "LocalWebRtcReceiver"

    def __init__(self, *args: Any) -> None:
        self._slots = threading.BoundedSemaphore(MAX_CONNECTIONS)
        super().__init__(*args)

    def process_request(self, request: Any, client_address: Any) -> None:
        if not self._slots.acquire(blocking=False):
            self.shutdown_request(request)
            return
        try:
            super().process_request(request, client_address)
        except Exception:
            self._slots.release()  # no thread was started
            raise

    def process_request_thread(self, request: Any, client_address: Any) -> None:
        try:
            super().process_request_thread(request, client_address)
        finally:
            self._slots.release()

    def handle_error(self, request: Any, client_address: Any) -> None:
        self.receiver._logger.debug("HTTP request failed", exc_info=True)


class _Server6(_Server):
    address_family = socket.AF_INET6


def _limited(wait: int | None) -> tuple[int, Any, dict[str, str]] | None:
    if wait is None:
        return None
    return 429, {"error": "Too many attempts"}, {"Retry-After": str(wait)}


class _Handler(BaseHTTPRequestHandler):
    server: _Server
    server_version = "ros2mobile-bridge"
    sys_version = ""
    timeout = _SOCKET_TIMEOUT_S

    def setup(self) -> None:
        super().setup()
        # ``timeout`` restarts with every byte, so it cannot bound a request.
        self._deadline = threading.Timer(REQUEST_DEADLINE_S, self._abort)
        self._deadline.daemon = True
        self._deadline.start()

    def finish(self) -> None:
        self._deadline.cancel()
        super().finish()

    def _abort(self) -> None:
        try:
            self.connection.shutdown(socket.SHUT_RDWR)  # ends a blocked read
        except OSError:
            pass

    def _read(self, length: int) -> bytes:
        data = self.rfile.read(length)
        self._deadline.cancel()
        return data

    def _refuse(self, status: int, error: str) -> None:
        """Reply without processing, after reading a body of acceptable size."""
        length = self.headers.get("Content-Length", "")
        if length.isdecimal() and int(length) <= MAX_BODY_BYTES:
            self._read(int(length))  # closing on unread data can lose the reply
        self._reply(status, {"error": error})

    def log_message(self, format: str, *args: Any) -> None:
        self.server.receiver._logger.debug("HTTP " + format, *args)

    def _reply(
        self, status: int, body: Any = None, headers: dict[str, str] | None = None
    ) -> None:
        data = b"" if body is None else json.dumps(body).encode("utf-8")
        self.send_response(status)
        allowed = self.server.receiver.allow_origin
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
        allowed = self.server.receiver.allow_origin
        # Browsers send Origin with every cross-origin POST; other clients need not.
        if allowed != "*" and self.headers.get("Origin") not in (None, allowed):
            self._refuse(403, "Origin not allowed")
            return
        # A page cannot send this type to another origin without a preflight.
        if self.headers.get_content_type() != "application/json":
            self._refuse(415, "Content-Type must be application/json")
            return
        status, body, headers = self.server.receiver.handle_offer(
            self.client_address[0], self.headers.get("Content-Length"), self._read
        )
        self._reply(status, body, headers)


class LocalWebRtcReceiver(WebRtcReceiver):
    """WebRTC source whose offers arrive on its own HTTP server.

    The port is bound on construction, so a port in use fails at startup.
    """

    def __init__(
        self,
        on_message: MessageHandler,
        key: str,
        *,
        on_disconnect: Callable[[], None] = lambda: None,
        host: str = DEFAULT_SIGNAL_HOST,
        port: int = DEFAULT_SIGNAL_PORT,
        allow_origin: str = "*",
        ice_servers: Any = (),
        logger: logging.Logger | None = None,
    ) -> None:
        if not SECRET_PATTERN.fullmatch(key):
            raise ValueError("key must be 26-128 letters and digits")
        super().__init__(
            on_message,
            on_disconnect=on_disconnect,
            ice_servers=ice_servers,
            logger=logger,
        )
        self.allow_origin = allow_origin
        self._key = key
        self._limiter = RateLimiter()
        self._guard = OfferGuard(key)
        # Offers arrive on separate HTTP threads; answer one at a time.
        self._offer_lock = threading.Lock()
        server_class = _Server6 if ":" in host else _Server
        self._server = server_class((host, port), _Handler)
        self._server.receiver = self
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

        def rejected(status: int, error: str) -> tuple[int, Any, dict[str, str]]:
            return _limited(self._limiter.failed(client, now)) or (
                status,
                {"error": error},
                {},
            )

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
            return rejected(400, "Expected a JSON body with sdp and mac")
        try:
            self._guard.check(sdp, mac)
        except WrongKey:
            self._warn(f"Rejected an offer with a wrong key from {client}")
            return rejected(403, "Wrong key")
        except ReplayedOffer:
            return rejected(409, "Offer was already used")
        over_limit = _limited(self._limiter.admit(client, now))
        if over_limit:
            return over_limit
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
