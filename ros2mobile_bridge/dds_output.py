"""Publish ROS 2 topics over Cyclone DDS, without a ROS 2 installation."""

from __future__ import annotations

import logging
import os
import re
import threading
import time
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence
from xml.sax.saxutils import quoteattr

from cyclonedds.core import DDSException
from cyclonedds.domain import Domain, DomainParticipant
from cyclonedds.pub import DataWriter
from cyclonedds.qos import Policy, Qos
from cyclonedds.topic import Topic
from cyclonedds.util import duration

from .dds_types import GRAPH_INFO, Types
from .local_signaling import lan_addresses
from .output import OutputUnavailable, WaitingOutput, to_ros_layout

LOGGER = logging.getLogger(__name__)
ADDRESS_CHECK_S = 5.0

# Fast DDS (the ROS 2 default) loses best-effort images sent in Cyclone's default
# 1.3 kB fragments; large ones look like those of a Fast DDS publisher.
_FRAGMENTS = (
    "<General><FragmentSize>65000B</FragmentSize>"
    "<MaxMessageSize>65500B</MaxMessageSize></General>"
)
# Linux holds up to 208 KiB for a computer that has just vanished. With a send
# buffer no larger than that, one camera image to it stops all publishing.
_SEND_BUFFER = '<Internal><SocketSendBufferSize max="208KiB"/></Internal>'
# More than that and Cyclone DDS does not start.
_MAX_INTERFACES = 4
_NAME = re.compile(r"[A-Za-z_]\w*", re.ASCII)


def _xml(body: str) -> str:
    return f'<CycloneDDS><Domain Id="any">{body}</Domain></CycloneDDS>'


def dds_config(
    *,
    localhost_only: bool = False,
    interface: str | None = None,
    peers: Sequence[str] = (),
    user: str | None = None,
    addresses: Sequence[str] = (),
) -> str:
    """Cyclone's comma-separated configuration list; later entries win.

    Our defaults, then the user's ``CYCLONEDDS_URI``, then the command line.
    """
    parts = [_xml(_FRAGMENTS + _SEND_BUFFER)]
    if user:
        parts.append(user)
    general = discovery = ""
    peers = list(peers)
    if localhost_only:
        # A ROS side limited to localhost looks for unicast peers, not multicast.
        peers.append("127.0.0.1")
        interface = "127.0.0.1"
    if addresses and not interface and not user:
        # As ROS 2 does: Cyclone alone picks one network, perhaps Docker's.
        items = "".join(
            f'<NetworkInterface address="{address}" presence_required="false"/>'
            for address in addresses[:_MAX_INTERFACES]
        )
        general = f"<General><Interfaces>{items}</Interfaces></General>"
    if interface:
        attribute = "address" if interface[0].isdigit() else "name"
        multicast = ' multicast="true"' if localhost_only else ""
        general = (
            f"<General><Interfaces><NetworkInterface {attribute}={quoteattr(interface)}"
            f"{multicast}/></Interfaces></General>"
        )
    if peers:
        items = "".join(f"<Peer address={quoteattr(peer)}/>" for peer in peers)
        discovery = (
            f"<Discovery><Peers>{items}</Peers>"
            "<ParticipantIndex>auto</ParticipantIndex>"
            # Keep calling: by default a peer that starts later is given up on.
            "<SPDPInterval>5s</SPDPInterval>"
            "<InitialLocatorPruneDelay>inf</InitialLocatorPruneDelay></Discovery>"
        )
    if general or discovery:
        parts.append(_xml(general + discovery))
    return ",".join(parts)


class _Publisher:
    def __init__(self, types: Types, message_type: str, writer: DataWriter) -> None:
        self._types, self._type, self.writer = types, message_type, writer

    def publish(self, message: Mapping[str, Any]) -> None:
        self.writer.write(self._types.build(self._type, to_ros_layout(message)))


def address_replaced(before: set[str], now: set[str]) -> bool:
    """Whether the network moved, not just went away or gained an interface."""
    return bool(now - before) and (not before or bool(before - now))


class DdsOutput(WaitingOutput):
    def __init__(
        self,
        node_name: str,
        *,
        distro: str = "jazzy",
        domain_id: int | None = None,
        msg_paths: Iterable[str | Path] = (),
        localhost_only: bool = False,
        interface: str | None = None,
        peers: Sequence[str] = (),
    ) -> None:
        super().__init__()
        if not _NAME.fullmatch(node_name):
            raise ValueError(f"invalid ROS node name: {node_name!r}")
        self._node_name = node_name
        self.types = Types(distro, msg_paths)
        if domain_id is None:
            domain_id = int(os.environ.get("ROS_DOMAIN_ID") or 0)
        addresses = lan_addresses()
        config = dds_config(
            localhost_only=localhost_only,
            interface=interface,
            peers=peers,
            user=os.environ.get("CYCLONEDDS_URI"),
            addresses=addresses,
        )
        try:
            self._domain = Domain(domain_id, config)
        except DDSException as exc:
            raise OutputUnavailable(
                "Cyclone DDS could not start: check --interface, --peer and "
                f"CYCLONEDDS_URI ({exc})"
            ) from exc
        self._participant = DomainParticipant(
            domain_id, qos=Qos(Policy.Userdata(data=b"enclave=/;"))
        )
        self._lock = threading.Lock()
        self._publishers: list[_Publisher] = []
        self._topics: dict[str, Topic] = {}
        self._graph = DataWriter(
            self._participant,
            Topic(self._participant, "ros_discovery_info", self.types.cls(GRAPH_INFO)),
            qos=Qos(
                Policy.Reliability.Reliable(duration(seconds=1)),
                Policy.Durability.TransientLocal,
                Policy.History.KeepLast(1),
                Policy.DataRepresentation(use_cdrv0_representation=True),
            ),
        )
        self._announce()
        # Cyclone DDS stays on the addresses it finds here.
        self._addresses = None if localhost_only else set(addresses)
        self._next_check = 0.0

    def _wait(self) -> None:
        super()._wait()
        now = time.monotonic()
        if self._addresses is None or now < self._next_check:
            return
        self._next_check = now + ADDRESS_CHECK_S
        if address_replaced(self._addresses, set(lan_addresses())):
            self._addresses = None  # say it once
            LOGGER.warning(
                "This computer's network address has changed: other computers may no "
                "longer get the ROS 2 topics. Restart the bridge."
            )

    def _gid(self, entity: Any) -> dict[str, list[int]]:
        return {"data": list(entity.guid.bytes.ljust(self.types.gid_size, b"\0"))}

    def _announce(self) -> None:
        """Tell the ROS graph which writers belong to this node."""
        self._graph.write(
            self.types.build(
                GRAPH_INFO,
                {
                    "gid": self._gid(self._participant),
                    "node_entities_info_seq": [
                        {
                            "node_namespace": "/",
                            "node_name": self._node_name,
                            "writer_gid_seq": [
                                self._gid(p.writer) for p in self._publishers
                            ],
                        }
                    ],
                },
            )
        )

    def create_publisher(
        self, topic: str, message_type: str, *, qos_profile: str, queue_size: int
    ) -> _Publisher:
        name = topic.removeprefix("/")
        if not all(_NAME.fullmatch(part) for part in name.split("/")):
            raise ValueError(f"invalid ROS topic name: {topic!r}")
        policies = [
            # Never wait for a slow reliable reader: publishing runs on the thread
            # that receives from the phone. A message that does not fit is dropped.
            Policy.Reliability.Reliable(0)
            if qos_profile == "reliable"
            else Policy.Reliability.BestEffort,
            Policy.Durability.Volatile,
            Policy.History.KeepLast(queue_size),
            Policy.DataRepresentation(use_cdrv0_representation=True),
        ]
        with self._lock:
            cls = self.types.cls(message_type)  # says so if the type is unknown
            type_hash = self.types.type_hash(message_type)
            if type_hash:
                policies.append(Policy.Userdata(data=f"typehash={type_hash};".encode()))
            if name not in self._topics:
                self._topics[name] = Topic(self._participant, "rt/" + name, cls)
            writer = DataWriter(self._participant, self._topics[name], qos=Qos(*policies))
            publisher = _Publisher(self.types, message_type, writer)
            self._publishers.append(publisher)
            self._announce()
        return publisher

    def close(self) -> None:
        super().close()
        # cyclonedds deletes entities when the Python objects are collected.
        with self._lock:
            if self._graph is None:
                return
            self._publishers.clear()
            self._announce()
            self._topics.clear()
            self._graph = self._participant = self._domain = None
