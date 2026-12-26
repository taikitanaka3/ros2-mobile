"""WebRTC DataChannel input for the bridge (used by ROS2Mobile Web).

The browser creates the offer and this process answers. Sensor data then flows
peer to peer as ``{"stream": "imu", "payload": {...}}`` JSON messages.

SDP is exchanged either directly with this process (``local_signaling``, the
default) or by polling a relay API of the web app (this module). Both SDPs carry
an HMAC keyed by a secret that is never sent to a signaling server, and they
contain the DTLS fingerprints, so nobody without the secret can connect or
tamper with the connection. In relay mode the pairing code is
``<room>.<secret>``.

``aiortc`` is imported only when a connection is made, so Zenoh users do not
need it installed.
"""

from __future__ import annotations

import abc
import asyncio
import hashlib
import hmac
import json
import logging
import re
import secrets
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from typing import Any, Iterable, Mapping, Sequence

from .interfaces import MessageCallback
from .joy_watchdog import DEFAULT_JOY_TIMEOUT_S, JoyWatchdog
from .node import StreamBinding

LOGGER = logging.getLogger(__name__)

DEFAULT_ICE_SERVERS = ("stun:stun.l.google.com:19302",)
# Polling: fast while someone is likely about to connect, slow otherwise.
DEFAULT_POLL_INTERVAL_S = 3.0
IDLE_POLL_INTERVAL_S = 10.0
CONNECTED_POLL_INTERVAL_S = 30.0
FAST_POLL_WINDOW_S = 300.0
MAX_MESSAGE_CHARS = 1_000_000
# No look-alike characters (0/o, 1/l/i): the code is typed on a phone.
ROOM_ALPHABET = "abcdefghjkmnpqrstuvwxyz23456789"
ROOM_LENGTH = 12
ROOM_PATTERN = re.compile(r"^[A-Za-z0-9]{10,64}$")
# 26 characters of the alphabet above carry more than 128 bits.
SECRET_LENGTH = 26
SECRET_PATTERN = re.compile(r"^[A-Za-z0-9]{26,128}$")
MAX_SEEN_OFFERS = 256
_HTTP_TIMEOUT_S = 10.0
_ERROR_LOG_COOLDOWN_S = 5.0


def random_code(length: int) -> str:
    return "".join(secrets.choice(ROOM_ALPHABET) for _ in range(length))


def generate_pairing_code() -> str:
    return f"{random_code(ROOM_LENGTH)}.{random_code(SECRET_LENGTH)}"


def parse_pairing_code(code: str) -> tuple[str, str]:
    """Split ``<room>.<secret>``. The error never repeats the input."""
    room, _, secret = code.strip().partition(".")
    if not ROOM_PATTERN.fullmatch(room) or not SECRET_PATTERN.fullmatch(secret):
        raise ValueError(
            "pairing code must be <room>.<secret>: 10-64 and 26-128 letters/digits"
        )
    return room, secret


def sign_sdp(secret: str, kind: str, sdp: str) -> str:
    message = f"{kind}\n{sdp}".encode("utf-8")
    return hmac.new(secret.encode("utf-8"), message, hashlib.sha256).hexdigest()


def verify_sdp(secret: str, kind: str, sdp: str, mac: Any) -> bool:
    if not isinstance(mac, str) or not mac.isascii():
        return False
    return hmac.compare_digest(sign_sdp(secret, kind, sdp), mac)


class WrongKey(ValueError):
    pass


class ReplayedOffer(ValueError):
    pass


class OfferGuard:
    """Accepts each authentic offer once. Safe to share between threads."""

    def __init__(self, secret: str) -> None:
        self._secret = secret
        self._seen: dict[str, None] = {}
        self._lock = threading.Lock()

    def add_new(self, mac: str) -> bool:
        """Remember a MAC. False if it was already there."""
        with self._lock:
            if mac in self._seen:
                return False
            self._seen[mac] = None
            if len(self._seen) > MAX_SEEN_OFFERS:
                del self._seen[next(iter(self._seen))]
            return True

    def check(self, sdp: str, mac: Any) -> None:
        """Verify, then deduplicate, so forged offers never enter the cache."""
        if not verify_sdp(self._secret, "offer", sdp, mac):
            raise WrongKey("ignored an offer with a wrong pairing secret")
        # A replayed offer must not be able to replace the current connection.
        if not self.add_new(mac):
            raise ReplayedOffer("ignored a replayed offer")


class SignalingClient:
    """Blocking, authenticating client for ``/api/signal/<room>/{offer,answer}``."""

    def __init__(self, base_url: str, pairing_code: str) -> None:
        if not base_url.startswith(("http://", "https://")):
            raise ValueError("signaling URL must start with http:// or https://")
        room, self._secret = parse_pairing_code(pairing_code)
        self._base = f"{base_url.rstrip('/')}/api/signal/{room}"
        # An HTTP proxy from the environment cannot reach this machine's localhost.
        local = urllib.parse.urlsplit(base_url).hostname in (
            "localhost",
            "127.0.0.1",
            "::1",
        )
        handlers = [urllib.request.ProxyHandler({})] if local else []
        self._opener = urllib.request.build_opener(*handlers)
        self._guard = OfferGuard(self._secret)

    def _request(self, kind: str, body: dict[str, str] | None = None) -> Any:
        request = urllib.request.Request(
            f"{self._base}/{kind}",
            data=None if body is None else json.dumps(body).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "User-Agent": "ros2mobile-bridge",
            },
            method="GET" if body is None else "POST",
        )
        with self._opener.open(request, timeout=_HTTP_TIMEOUT_S) as response:
            if response.status == 204:
                return None
            return json.loads(response.read().decode("utf-8"))

    def take_offer(self) -> dict[str, str] | None:
        """Consume the pending offer. Raises if it is not authentic."""
        offer = self._request("offer")
        if offer is None:
            return None
        if not all(isinstance(offer.get(key), str) for key in ("id", "sdp")):
            raise ValueError("signaling server returned a malformed offer")
        self._guard.check(offer["sdp"], offer.get("mac"))
        return offer

    def post_answer(self, offer_id: str, sdp: str) -> None:
        mac = sign_sdp(self._secret, "answer", sdp)
        self._request("answer", {"id": offer_id, "sdp": sdp, "mac": mac})


def _retry_after_s(error: urllib.error.HTTPError) -> float:
    try:
        seconds = float(error.headers.get("Retry-After", ""))
    except (AttributeError, ValueError):
        return 30.0
    return min(max(seconds, 1.0), 300.0)


class WebRtcSubscriber(abc.ABC):
    """``ZenohSubscriber``-compatible source fed by a WebRTC DataChannel.

    ``bindings`` map each subscribed topic back to the stream name that the
    browser puts in every message. Subclasses implement ``serve`` to obtain
    offers and pass them to ``_create_answer``.
    """

    def __init__(
        self,
        bindings: Iterable[StreamBinding],
        *,
        ice_servers: Sequence[str | Mapping[str, str]] = DEFAULT_ICE_SERVERS,
        logger: logging.Logger | None = None,
        joy_timeout_s: float = DEFAULT_JOY_TIMEOUT_S,
    ) -> None:
        self._joy_watchdog = JoyWatchdog(
            lambda payload: self._deliver("joy", payload), joy_timeout_s
        )
        self._streams = {b.zenoh_topic: b.stream for b in bindings}
        self._callbacks: dict[str, list[MessageCallback]] = {}
        self._ice_servers = list(ice_servers)
        self._logger = logger or LOGGER
        self._peer: Any = None
        self._thread: threading.Thread | None = None
        self._loop: asyncio.AbstractEventLoop | None = None
        self._task: asyncio.Task[None] | None = None
        self._ready = threading.Event()
        self._last_error_log = 0.0

    # -- ZenohSubscriber protocol --------------------------------------

    def subscribe(self, topic: str, callback: MessageCallback) -> None:
        stream = self._streams.get(topic)
        if stream is None:
            raise ValueError(f"No binding for topic: {topic}")
        self._callbacks.setdefault(stream, []).append(callback)

    # -- Message handling ----------------------------------------------

    def dispatch(self, message: Any) -> None:
        """Route one DataChannel message to the callbacks of its stream."""
        try:
            if len(message) > MAX_MESSAGE_CHARS:
                raise ValueError("message is too large")
            envelope = json.loads(message)
            stream = envelope["stream"]
            payload = envelope["payload"]
            if not isinstance(stream, str) or not isinstance(payload, dict):
                raise ValueError("expected a string stream and an object payload")
        except (ValueError, TypeError, KeyError, RecursionError) as exc:
            self._warn(f"Ignoring malformed WebRTC message: {exc}")
            return
        self._deliver(stream, payload)
        if stream == "joy" and stream in self._callbacks:
            self._joy_watchdog.feed(payload)

    def _deliver(self, stream: str, payload: dict[str, Any]) -> None:
        # Streams without a binding are dropped, like unsubscribed Zenoh keys.
        for callback in self._callbacks.get(stream, ()):
            callback(payload)

    def _warn(self, text: str) -> None:
        now = time.monotonic()
        if now - self._last_error_log >= _ERROR_LOG_COOLDOWN_S:
            self._last_error_log = now
            self._logger.warning("%s", text)

    # -- Connection lifecycle ------------------------------------------

    def start(self) -> None:
        """Serve connections on a background thread until ``close``."""
        if self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._run, name="webrtc-subscriber", daemon=True
        )
        self._thread.start()
        self._ready.wait()

    def close(self) -> None:
        if self._thread is None:
            return
        if self._loop is not None and self._task is not None:
            try:
                self._loop.call_soon_threadsafe(self._task.cancel)
            except RuntimeError:
                pass  # loop already closed
        self._thread.join(timeout=_HTTP_TIMEOUT_S + 5)
        self._thread = None

    def _run(self) -> None:
        async def main() -> None:
            self._loop = asyncio.get_running_loop()
            self._task = asyncio.current_task()
            self._ready.set()
            await self.serve()

        try:
            asyncio.run(main())
        except asyncio.CancelledError:
            pass
        except Exception:
            self._logger.exception("WebRTC subscriber stopped unexpectedly")
        finally:
            self._ready.set()

    @abc.abstractmethod
    async def serve(self) -> None:
        """Answer offers until cancelled, then close the peer."""

    def _set_connected(self, connected: bool) -> None:
        """Called when the current peer connects or goes away."""

    async def _close_peer(self) -> None:
        peer, self._peer = self._peer, None
        self._set_connected(False)
        # Before a replacement can send anything.
        self._joy_watchdog.reset()
        if peer is not None:
            await peer.close()

    async def _create_answer(self, offer_sdp: str) -> str:
        """Replace the current peer with one that answers ``offer_sdp``."""
        from aiortc import (
            RTCConfiguration,
            RTCIceServer,
            RTCPeerConnection,
            RTCSessionDescription,
        )

        await self._close_peer()
        # An empty list (not None) disables aiortc's default STUN server.
        peer = RTCPeerConnection(
            RTCConfiguration(
                iceServers=[
                    RTCIceServer(urls=server)
                    if isinstance(server, str)
                    else RTCIceServer(**server)
                    for server in self._ice_servers
                ]
            )
        )
        self._peer = peer

        @peer.on("datachannel")
        def on_datachannel(channel: Any) -> None:
            self._logger.info("DataChannel open label=%s", channel.label)

            @channel.on("message")
            def on_message(message: Any) -> None:
                # A replaced peer must not move the robot while it closes.
                if peer is self._peer:
                    self.dispatch(message)

            @channel.on("close")
            def on_close() -> None:
                if peer is self._peer:
                    self._set_connected(False)
                    self._joy_watchdog.flush()

        @peer.on("connectionstatechange")
        async def on_state_change() -> None:
            self._logger.info("WebRTC connection state: %s", peer.connectionState)
            if peer is self._peer:
                self._set_connected(peer.connectionState == "connected")
                if peer.connectionState in ("failed", "closed"):
                    self._joy_watchdog.flush()
            if peer.connectionState == "failed":
                await peer.close()

        await peer.setRemoteDescription(
            RTCSessionDescription(sdp=offer_sdp, type="offer")
        )
        # aiortc gathers all ICE candidates before setLocalDescription returns.
        await peer.setLocalDescription(await peer.createAnswer())
        return peer.localDescription.sdp


class RelayWebRtcSubscriber(WebRtcSubscriber):
    """Takes offers by polling the relay API of the web app."""

    def __init__(
        self,
        bindings: Iterable[StreamBinding],
        signaling: SignalingClient,
        *,
        ice_servers: Sequence[str | Mapping[str, str]] = DEFAULT_ICE_SERVERS,
        poll_interval_s: float = DEFAULT_POLL_INTERVAL_S,
        logger: logging.Logger | None = None,
        joy_timeout_s: float = DEFAULT_JOY_TIMEOUT_S,
    ) -> None:
        super().__init__(
            bindings,
            ice_servers=ice_servers,
            logger=logger,
            joy_timeout_s=joy_timeout_s,
        )
        self._signaling = signaling
        self._poll_interval_s = poll_interval_s
        self._connected = False
        self._fast_until = 0.0
        self._wake: asyncio.Event | None = None
        self._logged_interval: float | None = None

    def poll_interval(self, now: float) -> float:
        """Seconds until the next poll, given the connection state."""
        if self._connected:
            # Only a reload that was not noticed as a disconnect needs this.
            return max(CONNECTED_POLL_INTERVAL_S, self._poll_interval_s)
        if now < self._fast_until:
            return self._poll_interval_s
        return max(IDLE_POLL_INTERVAL_S, self._poll_interval_s)

    def _set_connected(self, connected: bool) -> None:
        if connected == self._connected:
            return
        self._connected = connected
        if not connected:
            self._fast_until = time.monotonic() + FAST_POLL_WINDOW_S
        if self._wake is not None:
            self._wake.set()

    async def _pause(self) -> None:
        interval = self.poll_interval(time.monotonic())
        if interval != self._logged_interval:
            self._logged_interval = interval
            self._logger.info("Signaling poll interval: %g s", interval)
        assert self._wake is not None
        try:
            # A state change cuts the wait short.
            await asyncio.wait_for(self._wake.wait(), timeout=interval)
        except asyncio.TimeoutError:
            pass
        self._wake.clear()

    async def serve(self) -> None:
        """Answer offers forever. A newer offer replaces the current peer."""
        self._wake = asyncio.Event()
        self._fast_until = time.monotonic() + FAST_POLL_WINDOW_S
        try:
            while True:
                try:
                    offer = await asyncio.to_thread(self._signaling.take_offer)
                    if offer is not None:
                        await self._answer(offer)
                except asyncio.CancelledError:
                    raise
                except urllib.error.HTTPError as exc:
                    if exc.code == 429:
                        delay = _retry_after_s(exc)
                        self._warn(f"Signaling rate limited; waiting {delay:g} s")
                        await asyncio.sleep(delay)
                        continue
                    detail = exc.read(300).decode("utf-8", "replace")
                    self._warn(f"Signaling failed: HTTP {exc.code} {detail}")
                except Exception as exc:
                    self._warn(f"WebRTC connection failed: {exc}")
                await self._pause()
        finally:
            await self._close_peer()

    async def _answer(self, offer: dict[str, str]) -> None:
        sdp = await self._create_answer(offer["sdp"])
        await asyncio.to_thread(self._signaling.post_answer, offer["id"], sdp)
