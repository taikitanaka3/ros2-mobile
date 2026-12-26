from __future__ import annotations

import argparse
import array
import importlib
import logging
import math
import os
import sys
from typing import Any, Mapping, Sequence

from .joy_watchdog import DEFAULT_JOY_TIMEOUT_S
from .node import BridgeNode, ROS_MESSAGE_TYPES, StreamBinding
from .local_signaling import (
    DEFAULT_SIGNAL_HOST,
    DEFAULT_SIGNAL_PORT,
    LocalWebRtcSubscriber,
    generate_key,
    lan_addresses,
)
from .webrtc import (
    DEFAULT_ICE_SERVERS,
    DEFAULT_POLL_INTERVAL_S,
    SECRET_PATTERN,
    RelayWebRtcSubscriber,
    SignalingClient,
    WebRtcSubscriber,
    generate_pairing_code,
    parse_pairing_code,
)

LOGGER = logging.getLogger(__name__)

DEFAULT_ZENOH_PREFIX = "ros2mobile"
DEFAULT_ROS_PREFIX = "/ros2mobile"

# Streams whose ROS topic differs from the simple /<prefix>/<stream> pattern.
_ROS_TOPIC_OVERRIDES: dict[str, str] = {
    "camera": f"{DEFAULT_ROS_PREFIX}/camera/image_raw",
    "front_camera": f"{DEFAULT_ROS_PREFIX}/front_camera/image_raw",
}

ALL_STREAMS = sorted(ROS_MESSAGE_TYPES)


def _default_binding(stream: str) -> StreamBinding:
    """Build the default StreamBinding for a given stream name."""
    zenoh_topic = f"{DEFAULT_ZENOH_PREFIX}/{stream}"
    ros_topic = _ROS_TOPIC_OVERRIDES.get(stream, f"{DEFAULT_ROS_PREFIX}/{stream}")
    return StreamBinding(stream=stream, zenoh_topic=zenoh_topic, ros_topic=ros_topic)
SENSOR_MESSAGE_CLASS_NAMES = {
    "sensor_msgs/msg/Imu": "Imu",
    "sensor_msgs/msg/NavSatFix": "NavSatFix",
    "sensor_msgs/msg/BatteryState": "BatteryState",
    "sensor_msgs/msg/Image": "Image",
    "sensor_msgs/msg/CompressedImage": "CompressedImage",
    "sensor_msgs/msg/Joy": "Joy",
    "sensor_msgs/msg/MagneticField": "MagneticField",
    "sensor_msgs/msg/FluidPressure": "FluidPressure",
    "sensor_msgs/msg/Range": "Range",
    "std_msgs/msg/Float32": "Float32",
}


class RuntimeDependencyError(RuntimeError):
    """Raised when required runtime dependencies are not installed."""


def parse_binding(value: str) -> StreamBinding:
    parts = [part.strip() for part in value.split(":", 2)]

    # Shorthand: just the stream name → expand to default zenoh/ros topics.
    if len(parts) == 1 and parts[0]:
        stream = parts[0]
        if stream not in ROS_MESSAGE_TYPES:
            known = ", ".join(ALL_STREAMS)
            raise argparse.ArgumentTypeError(
                f"Unsupported stream {stream!r}. Known streams: {known}"
            )
        return _default_binding(stream)

    if len(parts) != 3 or any(not part for part in parts):
        raise argparse.ArgumentTypeError(
            "Binding format must be STREAM or STREAM:ZENOH_KEY:ROS_TOPIC "
            "(example: imu  or  imu:ros2mobile/imu:/ros2mobile/imu)"
        )

    stream, zenoh_topic, ros_topic = parts
    if stream not in ROS_MESSAGE_TYPES:
        known = ", ".join(ALL_STREAMS)
        raise argparse.ArgumentTypeError(
            f"Unsupported stream {stream!r}. Known streams: {known}"
        )
    return StreamBinding(stream=stream, zenoh_topic=zenoh_topic, ros_topic=ros_topic)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="bridge-cli",
        description="Sensor bridge: Zenoh or WebRTC JSON -> ROS 2 messages.",
    )
    parser.add_argument(
        "--binding",
        action="append",
        type=parse_binding,
        metavar="STREAM[:ZENOH_KEY:ROS_TOPIC]",
        help=(
            "Route mapping for one stream. Repeat for multiple streams. "
            "Pass just the stream name (e.g. --binding imu) to use default "
            "Zenoh/ROS topics, or the full STREAM:ZENOH:ROS form for custom routes. "
            "Valid streams: " + ", ".join(ALL_STREAMS) + "."
        ),
    )
    parser.add_argument(
        "--all",
        action="store_true",
        default=False,
        dest="all_streams",
        help="Bind all supported streams with default Zenoh/ROS topics.",
    )
    parser.add_argument(
        "--transport",
        default="zenoh",
        choices=("zenoh", "webrtc"),
        help="zenoh (Android app, default) or webrtc (ROS2Mobile Web).",
    )
    local = parser.add_argument_group("webrtc: local signaling (default)")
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
        default="*",
        help="CORS origin allowed to call the signaling server (default: any).",
    )
    parser.add_argument(
        "--signaling-url",
        help="webrtc: relay mode through this web app's API instead of locally.",
    )
    parser.add_argument(
        "--room",
        help=(
            "webrtc relay: fixed pairing code <room>.<secret> (also "
            "ROS2MOBILE_ROOM). Generated when omitted. Keep it private."
        ),
    )
    ice = parser.add_mutually_exclusive_group()
    ice.add_argument(
        "--ice-server",
        action="append",
        metavar="URL",
        help=(
            "webrtc: STUN server URL, repeatable (default: none locally, "
            f"{DEFAULT_ICE_SERVERS[0]} in relay mode)."
        ),
    )
    ice.add_argument(
        "--no-stun",
        action="store_true",
        help="webrtc: use local network candidates only.",
    )
    parser.add_argument("--turn-url", help="webrtc: TURN server, e.g. turn:host:3478.")
    parser.add_argument("--turn-username", help="webrtc: TURN user name.")
    parser.add_argument(
        "--turn-credential",
        help="webrtc: TURN password (prefer ROS2MOBILE_TURN_CREDENTIAL).",
    )
    parser.add_argument(
        "--poll-interval",
        type=float,
        default=DEFAULT_POLL_INTERVAL_S,
        help=(
            "webrtc: fast signaling poll period in seconds, used for 5 minutes "
            "after start or disconnect (then 10 s; 30 s while connected)."
        ),
    )
    parser.add_argument(
        "--joy-timeout",
        type=float,
        default=DEFAULT_JOY_TIMEOUT_S,
        metavar="SEC",
        help=(
            "webrtc: publish a neutral Joy after this many seconds without one "
            "while a stick or button is held (default: "
            f"{DEFAULT_JOY_TIMEOUT_S}; longer for slow joystick rates; 0 disables)."
        ),
    )
    parser.add_argument(
        "--zenoh-endpoint",
        default="tcp/127.0.0.1:7447",
        help="Zenoh endpoint used to open a session.",
    )
    parser.add_argument(
        "--ros-node-name",
        default="android_bridge_node",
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
        help="Default ROS publisher reliability profile when payload does not override qos_profile.",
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


def _load_runtime_dependencies(transport: str = "zenoh") -> tuple[Any, Any, Any, Any]:
    errors: list[str] = []
    modules: dict[str, Any] = {}
    # install_hint is used only for pip-installable packages;
    # ROS packages (rclpy, sensor_msgs) have None as hint.
    transport_dependency = (
        ("aiortc", "-r bridge/requirements-webrtc.txt")
        if transport == "webrtc"
        else ("zenoh", "zenoh")
    )
    dependencies = [
        transport_dependency,
        ("rclpy", None),
        ("sensor_msgs.msg", None),
        ("std_msgs.msg", None),
    ]

    for module_name, install_name in dependencies:
        try:
            modules[module_name] = importlib.import_module(module_name)
        except ImportError as exc:
            if install_name is not None:
                errors.append(
                    f"- missing dependency {module_name!r}: "
                    f"`python3 -m pip install {install_name}` (import error: {exc})"
                )
            else:
                errors.append(
                    f"- missing dependency {module_name!r}: "
                    f"install your ROS 2 distro and source setup.bash (import error: {exc})"
                )

    if errors:
        errors.append(
            "For ROS2 packages (`rclpy`, `sensor_msgs`), install your ROS2 distro and source setup.bash."
        )
        raise RuntimeDependencyError("\n".join(errors))

    return (
        modules[transport_dependency[0]],
        modules["rclpy"],
        modules["sensor_msgs.msg"],
        modules["std_msgs.msg"],
    )


def _build_message_type_map(sensor_msgs_msg: Any, std_msgs_msg: Any) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for ros_message_type, class_name in SENSOR_MESSAGE_CLASS_NAMES.items():
        if ros_message_type.startswith("std_msgs/"):
            module = std_msgs_msg
        else:
            module = sensor_msgs_msg
        message_class = getattr(module, class_name, None)
        if message_class is None:
            raise RuntimeDependencyError(
                f"{ros_message_type}.{class_name} is missing. Verify ROS2 message packages."
            )
        result[ros_message_type] = message_class
    return result


def _set_ros_time_from_ms(stamp: Any, timestamp_ms: int) -> None:
    stamp.sec = int(timestamp_ms // 1000)
    stamp.nanosec = int(timestamp_ms % 1000) * 1_000_000


def _assign_ros_fields(
    target: Any, values: Mapping[str, Any], *, path: str = "$"
) -> None:
    for key, value in values.items():
        if key == "stamp_ms":
            if not isinstance(value, int):
                raise TypeError(
                    f"{path}.stamp_ms must be int, got {type(value).__name__}"
                )
            if hasattr(target, "stamp"):
                _set_ros_time_from_ms(target.stamp, value)
                continue
            if hasattr(target, "sec") and hasattr(target, "nanosec"):
                _set_ros_time_from_ms(target, value)
                continue
            raise AttributeError(
                f"{path}: cannot map stamp_ms to {target.__class__.__name__}"
            )

        if not hasattr(target, key):
            raise AttributeError(
                f"{path}: field {key!r} not found in {target.__class__.__name__}"
            )

        current = getattr(target, key)
        if isinstance(value, Mapping):
            _assign_ros_fields(current, value, path=f"{path}.{key}")
            continue
        if isinstance(value, bytes):
            # rclpy takes a uint8[] array as is, without per-element checks.
            value = array.array("B", value)
        setattr(target, key, value)


def _extract_zenoh_payload(sample: Any) -> Any:
    payload = getattr(sample, "payload", sample)
    if isinstance(payload, memoryview):
        return payload.tobytes()
    for method_name in ("to_bytes", "to_byte_array"):
        method = getattr(payload, method_name, None)
        if callable(method):
            return method()
    return payload


def _open_zenoh_session(zenoh: Any, endpoint: str) -> Any:
    config_cls = getattr(zenoh, "Config", None)
    if callable(config_cls):
        config = config_cls()
        insert_json5 = getattr(config, "insert_json5", None)
        if callable(insert_json5):
            insert_json5("connect/endpoints", f'["{endpoint}"]')
        return zenoh.open(config)

    try:
        return zenoh.open(endpoint)
    except TypeError:
        return zenoh.open()


class _RosPublisherAdapter:
    def __init__(self, publisher: Any, message_class: Any) -> None:
        self._publisher = publisher
        self._message_class = message_class

    def publish(self, message: Mapping[str, Any]) -> None:
        ros_message = self._message_class()
        _assign_ros_fields(ros_message, message)
        self._publisher.publish(ros_message)


class _RosPublisherFactoryAdapter:
    def __init__(
        self,
        node: Any,
        message_type_map: Mapping[str, Any],
        queue_size: int,
        default_qos: str,
        rclpy_qos: Any | None,
    ) -> None:
        self._node = node
        self._message_type_map = dict(message_type_map)
        self._queue_size = queue_size
        self._default_qos = default_qos
        self._rclpy_qos = rclpy_qos

    def create_publisher(
        self,
        topic: str,
        message_type: str,
        *,
        qos_profile: str | None = None,
        queue_size: int | None = None,
    ) -> _RosPublisherAdapter:
        message_class = self._message_type_map.get(message_type)
        if message_class is None:
            raise ValueError(f"Unsupported ROS message type: {message_type}")
        requested_qos = (qos_profile or self._default_qos).strip().lower()
        requested_queue_size = queue_size or self._queue_size
        if requested_queue_size <= 0:
            raise ValueError("queue_size must be > 0")
        qos_obj = _build_ros_qos_profile(
            self._rclpy_qos, requested_qos, requested_queue_size
        )
        publisher = self._node.create_publisher(message_class, topic, qos_obj)
        return _RosPublisherAdapter(publisher, message_class)


class _ZenohSubscriberAdapter:
    def __init__(self, session: Any) -> None:
        self._session = session
        self._handles: list[Any] = []

    def subscribe(self, topic: str, callback: Any) -> None:
        handle = self._session.declare_subscriber(
            topic, lambda sample: callback(_extract_zenoh_payload(sample))
        )
        self._handles.append(handle)

    def start(self) -> None:
        """Zenoh delivers as soon as a subscription is declared."""

    def close(self) -> None:
        for handle in self._handles:
            undeclare = getattr(handle, "undeclare", None)
            if callable(undeclare):
                undeclare()
        self._handles.clear()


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


def _print_qr(text: str) -> None:
    try:
        segno = importlib.import_module("segno")
    except ImportError:
        return
    try:
        segno.make(text, error="l").terminal(out=sys.stderr, compact=True)
    except (OSError, UnicodeError):
        LOGGER.warning("Could not draw the QR code; open the link instead.")


def _create_local_subscriber(args: argparse.Namespace) -> LocalWebRtcSubscriber:
    key = args.key or generate_key()
    subscriber = LocalWebRtcSubscriber(
        args.binding,
        key,
        host=args.signal_host,
        port=args.signal_port,
        allow_origin=args.allow_origin,
        ice_servers=_webrtc_ice_servers(args, ()),
        logger=LOGGER,
        joy_timeout_s=args.joy_timeout,
    )
    if args.signal_host in ("0.0.0.0", "::"):
        addresses = lan_addresses() or ["127.0.0.1"]
        LOGGER.warning(
            "Signaling listens on every interface, port %d: anyone on this "
            "network can reach it, but needs the key to connect.",
            subscriber.port,
        )
    else:
        addresses = [args.signal_host]
    urls = [
        f"http://[{a}]:{subscriber.port}" if ":" in a else f"http://{a}:{subscriber.port}"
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
    return subscriber


def _create_webrtc_subscriber(args: argparse.Namespace) -> WebRtcSubscriber:
    if not args.signaling_url:
        return _create_local_subscriber(args)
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
    return RelayWebRtcSubscriber(
        args.binding,
        SignalingClient(base_url, pairing_code),
        ice_servers=ice_servers,
        poll_interval_s=args.poll_interval,
        logger=LOGGER,
        joy_timeout_s=args.joy_timeout,
    )


def _configure_logging(level: str) -> None:
    logging.basicConfig(
        level=getattr(logging, level, logging.INFO),
        format="%(asctime)s %(levelname)s %(name)s - %(message)s",
    )


def _load_rclpy_qos_module() -> Any | None:
    try:
        return importlib.import_module("rclpy.qos")
    except ImportError:
        LOGGER.warning(
            "rclpy.qos is not available; falling back to integer queue depth publishers."
        )
        return None


def _build_ros_qos_profile(
    rclpy_qos: Any | None, qos_profile: str, queue_size: int
) -> Any:
    if rclpy_qos is None:
        return queue_size

    qos_profile_cls = getattr(rclpy_qos, "QoSProfile", None)
    reliability_policy = getattr(rclpy_qos, "ReliabilityPolicy", None)
    if qos_profile_cls is None or reliability_policy is None:
        return queue_size

    profile = qos_profile_cls(depth=queue_size)
    if qos_profile == "reliable":
        profile.reliability = reliability_policy.RELIABLE
    else:
        profile.reliability = reliability_policy.BEST_EFFORT
    return profile


def run(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.queue_size <= 0:
        parser.error("--queue-size must be > 0")

    # Resolve --all / --binding: mutually exclusive, at least one required.
    if args.all_streams and args.binding:
        parser.error("--all and --binding are mutually exclusive")
    if args.all_streams:
        args.binding = [_default_binding(s) for s in ALL_STREAMS]
    if not args.binding:
        parser.error("one of --all or --binding is required")

    if args.transport == "webrtc":
        for name in ("signaling_url", "app_url"):
            url = getattr(args, name)
            if url and not url.startswith(("http://", "https://")):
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
        transport_module, rclpy, sensor_msgs_msg, std_msgs_msg = (
            _load_runtime_dependencies(args.transport)
        )
        message_type_map = _build_message_type_map(sensor_msgs_msg, std_msgs_msg)
        rclpy_qos = _load_rclpy_qos_module()
    except RuntimeDependencyError as exc:
        LOGGER.error("%s", exc)
        return 2

    ros_node: Any | None = None
    session: Any | None = None
    subscriber: _ZenohSubscriberAdapter | WebRtcSubscriber | None = None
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
        if args.transport == "webrtc":
            subscriber = _create_webrtc_subscriber(args)
        else:
            session = _open_zenoh_session(transport_module, args.zenoh_endpoint)
            subscriber = _ZenohSubscriberAdapter(session)
        publisher_factory = _RosPublisherFactoryAdapter(
            ros_node,
            message_type_map,
            args.queue_size,
            args.default_qos,
            rclpy_qos,
        )

        bridge_node = BridgeNode(
            subscriber,
            publisher_factory,
            args.binding,
            on_error=lambda topic, exc, raw: LOGGER.error(
                "Bridge callback error topic=%s payload_type=%s error=%s",
                topic,
                type(raw).__name__,
                exc,
            ),
            logger=LOGGER,
            default_qos_profile=args.default_qos,
            default_queue_size=args.queue_size,
        )
        bridge_node.start()
        subscriber.start()
        LOGGER.info("Bridge started with %d binding(s)", len(args.binding))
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
        if subscriber is not None:
            subscriber.close()
        if session is not None:
            close = getattr(session, "close", None)
            if callable(close):
                close()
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
