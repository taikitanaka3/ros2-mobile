from __future__ import annotations

import argparse
import errno
import importlib
import logging
import math
import os
import socket
import sys
import urllib.parse
from typing import Any, Sequence

from .joy_watchdog import DEFAULT_JOY_TIMEOUT_S
from .node import BridgeNode, DEFAULT_QOS_PROFILE, DEFAULT_TOPICS
from .local_signaling import (
    DEFAULT_SIGNAL_HOST,
    DEFAULT_SIGNAL_PORT,
    LocalWebRtcReceiver,
    generate_key,
    lan_addresses,
)
from .output import OutputUnavailable
from .streams import Stream, load_plugin
from .webrtc import (
    DEFAULT_ICE_SERVERS,
    DEFAULT_POLL_INTERVAL_S,
    SECRET_PATTERN,
    RelayWebRtcReceiver,
    SignalingClient,
    WebRtcReceiver,
    generate_pairing_code,
    parse_pairing_code,
)

LOGGER = logging.getLogger(__name__)

ALL_STREAMS = sorted(DEFAULT_TOPICS)
OUTPUTS = ("dds", "rclpy", "json")
# Not imported here: cyclonedds has no wheels for some platforms.
ROS_DISTROS = ("jazzy", "humble")
# options that mean nothing to the other outputs
_OUTPUT_OPTIONS = {
    "ros_distro": "dds",
    "interface": "dds",
    "localhost_only": "dds",
    "peer": "dds",
    "msg_path": "dds",
    "json_full_data": "json",
}
_REMOVED_OPTIONS = {
    "--transport": "the bridge is WebRTC only; drop it",
    "--zenoh-endpoint": "the bridge is WebRTC only; drop it",
    "--binding": "use --only STREAM and --topic STREAM=ROS_TOPIC",
    "--all": "all streams are the default; drop it",
}


class _Removed(argparse.Action):
    def __call__(self, parser: Any, namespace: Any, values: Any, option: Any = None) -> None:
        parser.error(f"{option} was removed: {_REMOVED_OPTIONS[option]}")


def _parse_topic(value: str) -> tuple[str, str]:
    stream, _, topic = value.partition("=")
    if not topic.strip():
        raise argparse.ArgumentTypeError("expected STREAM=ROS_TOPIC, e.g. joy=/joy")
    return stream.strip(), topic.strip()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="ros2mobile-bridge",
        description="Publishes sensor data from a web client (WebRTC) to ROS 2.",
    )
    for option in _REMOVED_OPTIONS:
        parser.add_argument(option, nargs="?", action=_Removed, help=argparse.SUPPRESS)
    output = parser.add_argument_group("output")
    output.add_argument(
        "--output",
        default="dds",
        choices=OUTPUTS,
        help=(
            "dds: ROS 2 topics, no ROS installation needed (default); rclpy: a "
            "sourced ROS 2; json: one line per message on standard output."
        ),
    )
    output.add_argument(
        "--ros-distro",
        choices=ROS_DISTROS,
        help="dds: distribution of the ROS 2 side (default: jazzy).",
    )
    network = output.add_mutually_exclusive_group()
    network.add_argument(
        "--interface",
        metavar="NAME|IP",
        help="dds: network interface to use (default: Cyclone DDS picks one).",
    )
    network.add_argument(
        "--localhost-only",
        action="store_true",
        help="dds: talk to this machine only (also ROS_AUTOMATIC_DISCOVERY_RANGE).",
    )
    output.add_argument(
        "--peer",
        action="append",
        metavar="IP",
        help="dds: also look for ROS 2 at this address, repeatable (no multicast).",
    )
    output.add_argument(
        "--msg-path",
        action="append",
        metavar="DIR",
        help="dds: load <package>/msg/*.msg definitions found under DIR, repeatable.",
    )
    output.add_argument(
        "--plugin",
        action="append",
        metavar="FILE",
        help="add the streams of a Python file (see examples/); it is executed.",
    )
    output.add_argument(
        "--json-full-data",
        action="store_true",
        help="json: write byte arrays as base64 instead of only their length.",
    )
    parser.add_argument(
        "--only",
        action="append",
        metavar="STREAM",
        help=(
            "Publish only this stream, repeatable (default: all of "
            + ", ".join(ALL_STREAMS)
            + ")."
        ),
    )
    parser.add_argument(
        "--topic",
        action="append",
        type=_parse_topic,
        metavar="STREAM=ROS_TOPIC",
        help="Rename a stream's ROS topic, repeatable (default: /ros2mobile/...).",
    )
    parser.add_argument(
        "--sync-clock",
        action="store_true",
        help=(
            "Add the offset between the phone's clock and this computer's to the "
            "published stamps (default: the phone's time, with a warning if off)."
        ),
    )
    parser.add_argument(
        "--joy-timeout",
        type=float,
        default=DEFAULT_JOY_TIMEOUT_S,
        metavar="SEC",
        help=(
            "Publish a neutral Joy after this many seconds without one while a "
            f"stick or button is held (default: {DEFAULT_JOY_TIMEOUT_S}; longer "
            "for slow joystick rates; 0 disables)."
        ),
    )
    local = parser.add_argument_group("local signaling (default)")
    local.add_argument(
        "--app-url",
        help="URL of the web client, used to print a link and QR code.",
    )
    local.add_argument(
        "--signal-host",
        default=DEFAULT_SIGNAL_HOST,
        help=f"Signaling listen address (default: {DEFAULT_SIGNAL_HOST}, the LAN).",
    )
    local.add_argument(
        "--signal-port",
        type=int,
        default=DEFAULT_SIGNAL_PORT,
        help=f"Signaling port (default: {DEFAULT_SIGNAL_PORT}).",
    )
    local.add_argument(
        "--key",
        help="Fixed key, 26-128 letters/digits (also ROS2MOBILE_KEY). Keep it private.",
    )
    local.add_argument(
        "--allow-origin",
        help=(
            "web origin allowed to call the signaling server, or * for any "
            "(default: that of --app-url, else any)."
        ),
    )
    parser.add_argument(
        "--signaling-url",
        help="relay mode through this web client's API instead of locally.",
    )
    parser.add_argument(
        "--room",
        help=(
            "relay: fixed pairing code <room>.<secret> (also "
            "ROS2MOBILE_ROOM). Generated when omitted. Keep it private."
        ),
    )
    ice = parser.add_mutually_exclusive_group()
    ice.add_argument(
        "--ice-server",
        action="append",
        metavar="URL",
        help=(
            "STUN server URL, repeatable (default: none locally, "
            f"{DEFAULT_ICE_SERVERS[0]} in relay mode)."
        ),
    )
    ice.add_argument(
        "--no-stun",
        action="store_true",
        help="use local network candidates only.",
    )
    parser.add_argument("--turn-url", help="TURN server, e.g. turn:host:3478.")
    parser.add_argument("--turn-username", help="TURN user name.")
    parser.add_argument(
        "--turn-credential",
        help="TURN password (prefer ROS2MOBILE_TURN_CREDENTIAL).",
    )
    parser.add_argument(
        "--poll-interval",
        type=float,
        default=DEFAULT_POLL_INTERVAL_S,
        help=(
            "fast signaling poll period in seconds, used for 5 minutes "
            "after start or disconnect (then 10 s; 30 s while connected)."
        ),
    )
    parser.add_argument(
        "--ros-node-name",
        default="ros2mobile_bridge",
        help="ROS 2 node name used by the bridge.",
    )
    parser.add_argument(
        "--queue-size",
        default=10,
        type=int,
        help="ROS publisher queue depth.",
    )
    parser.add_argument(
        "--default-qos",
        default=DEFAULT_QOS_PROFILE,
        choices=("best_effort", "reliable"),
        help="ROS publisher reliability (default: %(default)s, which every "
        "subscriber can receive).",
    )
    parser.add_argument(
        "--log-level",
        default="INFO",
        choices=("DEBUG", "INFO", "WARNING", "ERROR", "CRITICAL"),
        help="Log level.",
    )
    parser.add_argument(
        "--ros-domain-id",
        type=_parse_domain_id,
        default=None,
        help="Override ROS_DOMAIN_ID (0-255) before starting the bridge node.",
    )
    return parser


def _parse_domain_id(value: str) -> int:
    stripped = value.strip()
    try:
        parsed = int(stripped, 10)
    except ValueError:
        raise argparse.ArgumentTypeError("ROS domain id must be an integer")
    if parsed < 0 or parsed > 255:
        raise argparse.ArgumentTypeError("ROS domain id must be between 0 and 255")
    return parsed


def _open_output(args: argparse.Namespace) -> Any:
    """The output asked for; it is imported only now, with what it needs."""
    if args.output == "json":
        from .json_output import JsonOutput

        return JsonOutput(full_data=args.json_full_data)
    if args.output == "rclpy":
        if args.ros_domain_id is not None:
            os.environ["ROS_DOMAIN_ID"] = str(args.ros_domain_id)
        from .rclpy_output import RclpyOutput

        return RclpyOutput(args.ros_node_name)
    try:
        from .dds_output import DdsOutput
    except Exception as exc:  # missing wheel, or its C library fails to load
        raise OutputUnavailable(
            f"--output dds is not available here ({exc}). cyclonedds has no wheels "
            "for some platforms, such as Linux aarch64: use --output rclpy with a "
            "sourced ROS 2, or --output json."
        ) from exc
    localhost_only = (
        args.localhost_only
        or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
        or os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    )
    return DdsOutput(
        args.ros_node_name,
        distro=args.ros_distro or "jazzy",
        domain_id=args.ros_domain_id,
        msg_paths=args.msg_path or (),
        localhost_only=localhost_only and not args.interface,
        interface=args.interface,
        peers=args.peer or (),
    )


def _webrtc_ice_servers(
    args: argparse.Namespace, default_stun: Sequence[str]
) -> list[str | dict[str, str]]:
    servers: list[str | dict[str, str]] = []
    if not args.no_stun:
        servers.extend(args.ice_server or default_stun)
    if args.turn_url:
        servers.append(
            {
                "urls": args.turn_url,
                "username": args.turn_username,
                "credential": args.turn_credential,
            }
        )
    return servers


def _origin(url: str) -> str:
    """The Origin header a browser sends for a page at ``url``."""
    parts = urllib.parse.urlsplit(url)
    host = parts.hostname or ""
    if ":" in host:
        host = f"[{host}]"
    default_port = {"http": 80, "https": 443}.get(parts.scheme)
    port = "" if parts.port in (None, default_port) else f":{parts.port}"
    return f"{parts.scheme}://{host}{port}"


def _allowed_origin(args: argparse.Namespace) -> str:
    url = args.allow_origin or args.app_url or "*"
    return url if url == "*" else _origin(url)


def _tell(text: str) -> None:
    """Print to standard error; a full disk or a closed pipe there stops nothing."""
    try:
        print(text, file=sys.stderr, flush=True)
    except OSError:
        pass


def _print_qr(text: str) -> None:
    try:
        segno = importlib.import_module("segno")
    except ImportError:
        return
    try:
        # Half blocks take a quarter of the space. sys.stderr would write \u2588 for
        # those its encoding lacks; colored spaces work in all of them.
        try:
            "\u2580\u2584\u2588".encode(sys.stderr.encoding or "ascii")
            compact = True
        except (LookupError, UnicodeError):
            compact = False
        segno.make(text, error="l").terminal(out=sys.stderr, compact=compact)
    except (OSError, UnicodeError):
        LOGGER.warning("Could not draw the QR code; open the link instead.")


class SignalingUnavailable(Exception):
    """The signaling address cannot be used; the message says what to do."""


def _listen_problem(exc: Exception, host: str, port: int) -> str | None:
    """What to tell the user about a failed bind, or None if it is unexpected."""
    if isinstance(exc, (socket.gaierror, UnicodeError)):
        return f"--signal-host {host!r} cannot be resolved."
    # Windows reports its own numbers.
    code = getattr(exc, "winerror", None) or getattr(exc, "errno", None)
    if code in (errno.EADDRINUSE, 10048):
        return (
            f"Port {port} is already in use. Check that no other ros2mobile-bridge "
            "is running, or choose another with --signal-port."
        )
    if code in (errno.EADDRNOTAVAIL, 10049):
        return f"--signal-host {host} is not an address of this computer."
    if code in (errno.EACCES, 10013):
        return (
            f"No permission to listen on port {port}; choose one from 1024 up "
            "with --signal-port."
        )
    return None


def _create_local_receiver(
    args: argparse.Namespace, node: BridgeNode
) -> LocalWebRtcReceiver:
    key = args.key or generate_key()
    try:
        receiver = LocalWebRtcReceiver(
            node.handle,
            key,
            on_disconnect=node.release,
            host=args.signal_host,
            port=args.signal_port,
            allow_origin=_allowed_origin(args),
            ice_servers=_webrtc_ice_servers(args, ()),
            logger=LOGGER,
        )
    except (OSError, UnicodeError) as exc:
        problem = _listen_problem(exc, args.signal_host, args.signal_port)
        if problem is None:
            raise
        raise SignalingUnavailable(problem) from exc
    if args.signal_host in ("0.0.0.0", "::"):
        addresses = lan_addresses()
        LOGGER.warning(
            "Signaling listens on every interface, port %d: anyone on this "
            "network can reach it, but needs the key to connect.",
            receiver.port,
        )
        if not addresses:
            LOGGER.warning(
                "This computer has no network address, so a phone cannot reach the "
                "address below. Join the phone's network, then restart the bridge."
            )
            addresses = ["127.0.0.1"]
    else:
        addresses = [args.signal_host]
    urls = [
        f"http://[{a}]:{receiver.port}" if ":" in a else f"http://{a}:{receiver.port}"
        for a in addresses
    ]
    # Printed, never logged: the key lets its holder publish to the topics.
    # The URL fragment is not sent to the web server.
    if args.app_url:
        base = args.app_url.rstrip("/")
        links = [f"{base}/?signal={url}#key={key}" for url in urls]
        _tell("\n".join(["\nOpen on the phone (same network):", *(f"  {i}" for i in links)]))
        _print_qr(links[0])
    else:
        _tell(
            "\nEnter these in the web client, Local mode (or pass --app-url for a link):\n"
            f"  Bridge URL: {'  or  '.join(urls)}\n  Key: {key}\n"
        )
    return receiver


def _create_receiver(args: argparse.Namespace, node: BridgeNode) -> WebRtcReceiver:
    if not args.signaling_url:
        return _create_local_receiver(args, node)
    pairing_code = args.room or generate_pairing_code()
    room, secret = parse_pairing_code(pairing_code)
    base_url = args.signaling_url.rstrip("/")
    ice_servers = _webrtc_ice_servers(args, DEFAULT_ICE_SERVERS)
    # Printed, never logged: the secret lets its holder publish to the topics.
    # The URL fragment is not sent to the web server.
    _tell(
        f"\nOpen on the phone: {base_url}/?room={room}#key={secret}\n"
        f"Or paste this pairing code: {room}.{secret}\n"
    )
    return RelayWebRtcReceiver(
        node.handle,
        SignalingClient(base_url, pairing_code),
        on_disconnect=node.release,
        ice_servers=ice_servers,
        poll_interval_s=args.poll_interval,
        logger=LOGGER,
    )


def _configure_logging(level: str) -> None:
    logging.basicConfig(
        level=getattr(logging, level, logging.INFO),
        format="%(asctime)s %(levelname)s %(name)s - %(message)s",
    )


def run(argv: Sequence[str] | None = None) -> int:
    if sys.stderr is None:  # closed; its number must not go to the next socket
        sys.stderr = open(os.devnull, "w")
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.queue_size <= 0:
        parser.error("--queue-size must be > 0")
    for name, output_name in _OUTPUT_OPTIONS.items():
        if getattr(args, name) and args.output != output_name:
            flag = "--" + name.replace("_", "-")
            parser.error(f"{flag} is only for --output {output_name}")

    try:
        plugins: list[Stream] = [
            stream for path in args.plugin or () for stream in load_plugin(path)
        ]
    except Exception as exc:
        parser.error(f"--plugin: {exc}")
    topics = dict(DEFAULT_TOPICS)
    for stream in plugins:
        if stream.name in topics:
            parser.error(f"--plugin: stream {stream.name!r} already exists")
        topics[stream.name] = stream.topic
    known = ", ".join(sorted(topics))
    renamed = args.topic or []
    for name in [*(args.only or ()), *(stream for stream, _ in renamed)]:
        if name not in topics:
            parser.error(f"unsupported stream {name!r}; known streams: {known}")
    if args.only:
        topics = {stream: topics[stream] for stream in args.only}
    for stream, topic in renamed:
        if stream not in topics:
            parser.error(f"--topic {stream}=... but --only leaves {stream} out")
        topics[stream] = topic

    for name in ("signaling_url", "app_url", "allow_origin"):
        url = getattr(args, name)
        if url and url != "*" and not url.startswith(("http://", "https://")):
            flag = "--" + name.replace("_", "-")
            parser.error(f"{flag} must start with http:// or https://")
    if args.signaling_url:
        args.room = args.room or os.environ.get("ROS2MOBILE_ROOM") or None
        if args.room is not None:
            try:
                parse_pairing_code(args.room)
            except ValueError as exc:
                parser.error(f"--room: {exc}")
    else:
        if args.room:
            parser.error("--room is for relay mode; it needs --signaling-url")
        args.key = args.key or os.environ.get("ROS2MOBILE_KEY") or None
        if args.key is not None and not SECRET_PATTERN.fullmatch(args.key):
            parser.error("--key must be 26-128 letters and digits")
        if not 0 <= args.signal_port <= 65535:
            parser.error("--signal-port must be 0-65535")
    args.turn_credential = args.turn_credential or os.environ.get(
        "ROS2MOBILE_TURN_CREDENTIAL"
    )
    if args.turn_url:
        if not args.turn_url.startswith(("turn:", "turns:")):
            parser.error("--turn-url must start with turn: or turns:")
        if not args.turn_username or not args.turn_credential:
            parser.error(
                "--turn-url requires --turn-username and --turn-credential "
                "(or ROS2MOBILE_TURN_CREDENTIAL)"
            )
    if args.poll_interval < 1:
        parser.error("--poll-interval must be at least 1")
    if not (math.isfinite(args.joy_timeout) and args.joy_timeout >= 0):
        parser.error("--joy-timeout must be 0 or more seconds")

    _configure_logging(args.log_level)

    output: Any = None
    receiver: WebRtcReceiver | None = None
    try:
        try:
            importlib.import_module("aiortc")
        except ImportError as exc:
            raise OutputUnavailable(f"aiortc is not installed ({exc})") from exc
        output = _open_output(args)
        node = BridgeNode(
            output,
            topics,
            default_qos_profile=args.default_qos,
            default_queue_size=args.queue_size,
            joy_timeout_s=args.joy_timeout,
            logger=LOGGER,
            plugins=plugins,
            sync_clock=args.sync_clock,
        )
        receiver = _create_receiver(args, node)
        receiver.start()
        LOGGER.info(
            "Bridge started with %d stream(s), output %s", len(topics), args.output
        )
        output.spin()
        return 0
    except KeyboardInterrupt:
        LOGGER.info("Bridge interrupted by user")
        return 0
    except OutputUnavailable as exc:
        LOGGER.error("%s", exc)
        return 2
    except SignalingUnavailable as exc:
        LOGGER.error("%s", exc)
        return 1
    except Exception:
        LOGGER.exception("Bridge runtime failed")
        return 1
    finally:
        # The receiver first: closing it releases a held joystick.
        if receiver is not None:
            receiver.close()
        if output is not None:
            output.close()


def main() -> None:
    raise SystemExit(run())


if __name__ == "__main__":
    main()
