"""WebRTC DataChannel input for the bridge (used by ROS2Mobile Web).

The browser creates the offer and this process answers. SDP is exchanged by
polling the web app's signaling API; sensor data then flows peer to peer as
``{"stream": "imu", "payload": {...}}`` JSON messages.

``aiortc`` is imported only when a connection is made, so Zenoh users do not
need it installed.
"""

from __future__ import annotations

import asyncio
import json
import logging
import re
import secrets
import threading
import time
import urllib.error
import urllib.request
from typing import Any, Iterable, Sequence

from .interfaces import MessageCallback
from .node import StreamBinding

LOGGER = logging.getLogger(__name__)

DEFAULT_ICE_SERVERS = ("stun:stun.l.google.com:19302",)
DEFAULT_POLL_INTERVAL_S = 3.0
MAX_MESSAGE_CHARS = 1_000_000
# No look-alike characters (0/o, 1/l/i): the code is typed on a phone.
ROOM_ALPHABET = "abcdefghjkmnpqrstuvwxyz23456789"
ROOM_LENGTH = 12
ROOM_PATTERN = re.compile(r"^[A-Za-z0-9]{10,64}$")
_HTTP_TIMEOUT_S = 10.0
_ERROR_LOG_COOLDOWN_S = 5.0


def generate_room_code() -> str:
    return "".join(secrets.choice(ROOM_ALPHABET) for _ in range(ROOM_LENGTH))


class SignalingClient:
    """Blocking HTTP client for ``/api/signal/<room>/{offer,answer}``."""

    def __init__(self, base_url: str, room: str) -> None:
        if not base_url.startswith(("http://", "https://")):
            raise ValueError("signaling URL must start with http:// or https://")
        if not ROOM_PATTERN.fullmatch(room):
            raise ValueError("room code must be 10-64 letters and digits")
        self._base = f"{base_url.rstrip('/')}/api/signal/{room}"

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
        with urllib.request.urlopen(request, timeout=_HTTP_TIMEOUT_S) as response:
            if response.status == 204:
                return None
            return json.loads(response.read().decode("utf-8"))

    def take_offer(self) -> dict[str, str] | None:
        """Return and consume the pending offer, or None."""
        offer = self._request("offer")
        if offer is None:
            return None
        if not all(isinstance(offer.get(key), str) for key in ("id", "sdp")):
            raise ValueError("signaling server returned a malformed offer")
        return offer

    def post_answer(self, offer_id: str, sdp: str) -> None:
        self._request("answer", {"id": offer_id, "sdp": sdp})


class WebRtcSubscriber:
    """``ZenohSubscriber``-compatible source fed by a WebRTC DataChannel.

    ``bindings`` map each subscribed topic back to the stream name that the
    browser puts in every message.
    """

    def __init__(
        self,
        bindings: Iterable[StreamBinding],
        signaling: SignalingClient,
        *,
        ice_servers: Sequence[str] = DEFAULT_ICE_SERVERS,
        poll_interval_s: float = DEFAULT_POLL_INTERVAL_S,
        logger: logging.Logger | None = None,
    ) -> None:
        self._streams = {b.zenoh_topic: b.stream for b in bindings}
        self._callbacks: dict[str, list[MessageCallback]] = {}
        self._signaling = signaling
        self._ice_servers = list(ice_servers)
        self._poll_interval_s = poll_interval_s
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

    async def serve(self) -> None:
        """Answer offers forever. A newer offer replaces the current peer."""
        try:
            while True:
                try:
                    offer = await asyncio.to_thread(self._signaling.take_offer)
                    if offer is not None:
                        await self._answer(offer)
                except asyncio.CancelledError:
                    raise
                except urllib.error.HTTPError as exc:
                    detail = exc.read(300).decode("utf-8", "replace")
                    self._warn(f"Signaling failed: HTTP {exc.code} {detail}")
                except Exception as exc:
                    self._warn(f"WebRTC connection failed: {exc}")
                await asyncio.sleep(self._poll_interval_s)
        finally:
            await self._close_peer()

    async def _close_peer(self) -> None:
        peer, self._peer = self._peer, None
        if peer is not None:
            await peer.close()

    async def _answer(self, offer: dict[str, str]) -> None:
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
                iceServers=[RTCIceServer(urls=url) for url in self._ice_servers]
            )
        )
        self._peer = peer

        @peer.on("datachannel")
        def on_datachannel(channel: Any) -> None:
            self._logger.info("DataChannel open label=%s", channel.label)
            channel.on("message", self.dispatch)

        @peer.on("connectionstatechange")
        async def on_state_change() -> None:
            self._logger.info("WebRTC connection state: %s", peer.connectionState)
            if peer.connectionState == "failed":
                await peer.close()

        await peer.setRemoteDescription(
            RTCSessionDescription(sdp=offer["sdp"], type="offer")
        )
        # aiortc gathers all ICE candidates before setLocalDescription returns.
        await peer.setLocalDescription(await peer.createAnswer())
        await asyncio.to_thread(
            self._signaling.post_answer, offer["id"], peer.localDescription.sdp
        )
