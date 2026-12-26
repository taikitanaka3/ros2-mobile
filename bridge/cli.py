from __future__ import annotations

import argparse
import importlib
import logging
import math
import os
import sys
import urllib.parse
from typing import Any, Sequence

from .joy_watchdog import DEFAULT_JOY_TIMEOUT_S
from .node import BridgeNode, DEFAULT_TOPICS
from .local_signaling import (
    DEFAULT_SIGNAL_HOST,
    DEFAULT_SIGNAL_PORT,
    LocalWebRtcReceiver,
    generate_key,
    lan_addresses,
)
from .ros import (
    RosPublisherFactoryAdapter,
    build_message_type_map,
    load_rclpy_qos_module,
)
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
_REMOVED_OPTIONS = {
    "--transport": "the bridge is WebRTC only; drop it",
    "--zenoh-endpoint": "the bridge is WebRTC only; drop it",
    "--binding": "use --only STREAM and --topic STREAM=ROS_TOPIC",
    "--all": "all streams are the default; drop it",
}


class RuntimeDependencyError(RuntimeError):
    """Raised when required runtime dependencies are not installed."""


class _Removed(argparse.Action):
    def __call__(self, parser: Any, namespace: Any, values: Any, option: Any = None) -> None:
        parser.error(f"{option} was removed: {_REMOVED_OPTIONS[option]}")


def _parse_stream(value: str) -> str:
    if value not in DEFAULT_TOPICS:
        raise argparse.ArgumentTypeError(
            f"Unsupported stream {value!r}. Known streams: {', '.join(ALL_STREAMS)}"
        )
    return value


def _parse_topic(value: str) -> tuple[str, str]:
    stream, _, topic = value.partition("=")
    if not topic.strip():
        raise argparse.ArgumentTypeError("expected STREAM=ROS_TOPIC, e.g. joy=/joy")
    return _parse_stream(stream.strip()), topic.strip()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python3 -m bridge",
        description="Publishes sensor data from ROS2Mobile Web (WebRTC) to ROS 2.",
    )
    for option in _REMOVED_OPTIONS:
        parser.add_argument(option, nargs="?", action=_Removed, help=argparse.SUPPRESS)
    parser.add_argument(
        "--only",
        action="append",
        type=_parse_stream,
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
        help="URL of the deployed web app, used to print a link and QR code.",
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
        help="relay mode through this web app's API instead of locally.",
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
        help="ROS2 node name used by the bridge.",
    )
    parser.add_argument(
        "--queue-size",
        default=10,
        type=int,
        help="ROS publisher queue depth.",
    )
    parser.add_argument(
        "--default-qos",
        default="best_effort",
        choices=("best_effort", "reliable"),
        help="ROS publisher reliability.",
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


def _load_runtime_dependencies() -> tuple[Any, Any, Any]:
    """Return rclpy, sensor_msgs.msg and std_msgs.msg; also check aiortc."""
    errors: list[str] = []
    modules: dict[str, Any] = {}
    for module_name in ("aiortc", "rclpy", "sensor_msgs.msg", "std_msgs.msg"):
        try:
            modules[module_name] = importlib.import_module(module_name)
        except ImportError as exc:
            hint = (
                "`python3 -m pip install -r bridge/requirements.txt`"
                if module_name == "aiortc"
                else "install your ROS 2 distro and source setup.bash"
            )
            errors.append(f"- missing dependency {module_name!r}: {hint} ({exc})")
    if errors:
        raise RuntimeDependencyError("\n".join(errors))
    return modules["rclpy"], modules["sensor_msgs.msg"], modules["std_msgs.msg"]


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


def _print_qr(text: str) -> None:
    try:
        segno = importlib.import_module("segno")
    except ImportError:
        return
    try:
        segno.make(text, error="l").terminal(out=sys.stderr, compact=True)
    except (OSError, UnicodeError):
        LOGGER.warning("Could not draw the QR code; open the link instead.")


def _create_local_receiver(
    args: argparse.Namespace, node: BridgeNode
) -> LocalWebRtcReceiver:
    key = args.key or generate_key()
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
    if args.signal_host in ("0.0.0.0", "::"):
        addresses = lan_addresses() or ["127.0.0.1"]
        LOGGER.warning(
            "Signaling listens on every interface, port %d: anyone on this "
            "network can reach it, but needs the key to connect.",
            receiver.port,
        )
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
        print("\nOpen on the phone (same network):", file=sys.stderr)
        for link in links:
            print(f"  {link}", file=sys.stderr)
        _print_qr(links[0])
    else:
        print(
            "\nEnter these in the web app, Local mode (or pass --app-url for a link):\n"
            f"  Bridge URL: {'  or  '.join(urls)}\n  Key: {key}\n",
            file=sys.stderr,
        )
    sys.stderr.flush()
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
    print(
        f"\nOpen on the phone: {base_url}/?room={room}#key={secret}\n"
        f"Or paste this pairing code: {room}.{secret}\n",
        file=sys.stderr,
        flush=True,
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
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.queue_size <= 0:
        parser.error("--queue-size must be > 0")

    topics = dict(DEFAULT_TOPICS)
    if args.only:
        topics = {stream: topics[stream] for stream in args.only}
    for stream, topic in args.topic or ():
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

    if args.ros_domain_id is not None:
        os.environ["ROS_DOMAIN_ID"] = str(args.ros_domain_id)
        LOGGER.info("Using ROS_DOMAIN_ID=%d", args.ros_domain_id)

    try:
        rclpy, sensor_msgs_msg, std_msgs_msg = _load_runtime_dependencies()
        message_type_map = build_message_type_map(sensor_msgs_msg, std_msgs_msg)
        rclpy_qos = load_rclpy_qos_module()
    except RuntimeError as exc:
        LOGGER.error("%s", exc)
        return 2

    ros_node: Any | None = None
    receiver: WebRtcReceiver | None = None
    external_shutdown_exception: type[BaseException] | None = None

    try:
        rclpy.init(args=None)
        try:
            rclpy_executors = importlib.import_module("rclpy.executors")
            candidate = getattr(rclpy_executors, "ExternalShutdownException", None)
            if isinstance(candidate, type) and issubclass(candidate, BaseException):
                external_shutdown_exception = candidate
        except ImportError:
            external_shutdown_exception = None
        ros_node = rclpy.create_node(args.ros_node_name)
        node = BridgeNode(
            RosPublisherFactoryAdapter(ros_node, message_type_map, rclpy_qos),
            topics,
            default_qos_profile=args.default_qos,
            default_queue_size=args.queue_size,
            joy_timeout_s=args.joy_timeout,
            logger=LOGGER,
        )
        receiver = _create_receiver(args, node)
        receiver.start()
        LOGGER.info("Bridge started with %d stream(s)", len(topics))
        rclpy.spin(ros_node)
        return 0
    except KeyboardInterrupt:
        LOGGER.info("Bridge interrupted by user")
        return 0
    except Exception as exc:
        if external_shutdown_exception is not None and isinstance(
            exc, external_shutdown_exception
        ):
            LOGGER.info("Bridge stopped by external shutdown")
            return 0
        LOGGER.exception("Bridge runtime failed")
        return 1
    finally:
        if receiver is not None:
            receiver.close()
        if ros_node is not None:
            destroy_node = getattr(ros_node, "destroy_node", None)
            if callable(destroy_node):
                destroy_node()
        shutdown = getattr(rclpy, "shutdown", None)
        ok = getattr(rclpy, "ok", None)
        if callable(shutdown):
            should_shutdown = True
            if callable(ok):
                try:
                    should_shutdown = bool(ok())
                except Exception:
                    should_shutdown = True
            if should_shutdown:
                shutdown()


def main() -> None:
    raise SystemExit(run())


if __name__ == "__main__":
    main()
