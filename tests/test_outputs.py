import io
import json
import sys
import time
from pathlib import Path

import pytest
from fakes import FakePublisherFactory
from payloads import IMAGE, PAYLOADS

from ros2mobile_bridge import cli
from ros2mobile_bridge.json_output import JsonOutput
from ros2mobile_bridge.node import DEFAULT_TOPICS, BridgeNode
from ros2mobile_bridge.output import OutputUnavailable, to_ros_layout
from ros2mobile_bridge.schema_validation import SchemaValidationError
from ros2mobile_bridge.streams import load_plugin

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "phone_status"
STATUS = {
    "timestamp_ms": 1_700_000_000_123, "frame_id": "phone_link",
    "device": "phone", "battery_level": 0.5, "charging": True,
}


def publish_all(factory, **kwargs):
    plugins = load_plugin(EXAMPLE / "plugin.py")
    topics = {**DEFAULT_TOPICS, **{s.name: s.topic for s in plugins}}
    node = BridgeNode(factory, topics, joy_timeout_s=0, plugins=plugins, **kwargs)
    for stream, payload in {**PAYLOADS, "status": STATUS}.items():
        node.handle(stream, payload)


def json_lines(**kwargs):
    buffer = io.StringIO()
    output = JsonOutput(stream=buffer, **kwargs)
    try:
        publish_all(output)
    finally:
        output.close()
    return {line["topic"]: line for line in map(json.loads, buffer.getvalue().splitlines())}


def test_header_becomes_std_msgs_header() -> None:
    message = {"header": {"stamp_ms": 1234, "frame_id": "a"}, "items": [{"v": 1}]}
    assert to_ros_layout(message) == {
        "header": {"stamp": {"sec": 1, "nanosec": 234_000_000}, "frame_id": "a"},
        "items": [{"v": 1}],
    }


def test_json_has_one_line_per_stream_and_hides_data() -> None:
    lines = json_lines()
    assert len(lines) == len(PAYLOADS) + 1
    camera = lines["/ros2mobile/camera/image_raw/compressed"]
    assert camera["type"] == "sensor_msgs/msg/CompressedImage"
    assert camera["message"]["data"] == {"bytes": len(IMAGE)}
    assert camera["message"]["header"]["stamp"] == {"sec": 1_700_000_000, "nanosec": 123_000_000}
    assert lines["/ros2mobile/status"]["message"]["device"] == "phone"


def test_json_full_data_and_print_goes_to_stderr(capsys: pytest.CaptureFixture[str]) -> None:
    output = JsonOutput(full_data=True)
    try:
        print("not data")
        BridgeNode(output, {"camera": "/c"}, joy_timeout_s=0).handle("camera", PAYLOADS["camera"])
    finally:
        output.close()
    captured = capsys.readouterr()
    assert json.loads(captured.out)["message"]["data"] == {
        "base64": PAYLOADS["camera"]["data_base64"]
    }
    assert captured.err == "not data\n"


@pytest.mark.parametrize(
    "payload",
    [{**STATUS, "battery_level": 2}, {**STATUS, "extra": 1}, {**STATUS, "timestamp_ms": float("inf")}],
)
def test_plugin_payloads_are_validated(payload) -> None:
    factory = FakePublisherFactory()
    plugin, = load_plugin(EXAMPLE / "plugin.py")
    node = BridgeNode(factory, {"status": "/s"}, plugins=[plugin])
    node.handle("status", payload)
    assert factory.publishers["/s"].messages == []
    with pytest.raises((SchemaValidationError, OverflowError)):
        plugin.transform(payload)


@pytest.mark.parametrize(
    "argv",
    [
        ["--output", "json", "--peer", "10.0.0.1"],
        ["--output", "rclpy", "--msg-path", "."],
        ["--json-full-data"],
        ["--interface", "lo", "--localhost-only"],
        ["--plugin", "no-such-file.py"],
    ],
)
def test_bad_output_options(argv: list[str]) -> None:
    with pytest.raises(SystemExit) as error:
        cli.run(argv)
    assert error.value.code == 2


@pytest.mark.parametrize(
    "output, missing, advice",
    [("dds", "cyclonedds", "--output rclpy"), ("rclpy", "rclpy", "--output dds")],
)
def test_missing_dependency_names_the_alternative(
    monkeypatch: pytest.MonkeyPatch, output: str, missing: str, advice: str
) -> None:
    # None in sys.modules makes the import fail, as on a system without it.
    for name in list(sys.modules):
        if name.split(".")[0] == missing or name == "ros2mobile_bridge.dds_output":
            monkeypatch.delitem(sys.modules, name)
    monkeypatch.setitem(sys.modules, missing, None)
    monkeypatch.delattr("ros2mobile_bridge.dds_output", raising=False)
    args = cli.build_parser().parse_args(["--output", output])
    with pytest.raises(OutputUnavailable, match=advice):
        cli._open_output(args)


# Everything below needs cyclonedds, which has no wheels on some platforms.
pytest.importorskip("cyclonedds")

from cyclonedds.domain import DomainParticipant  # noqa: E402
from cyclonedds.qos import Policy, Qos  # noqa: E402
from cyclonedds.sub import DataReader  # noqa: E402
from cyclonedds.topic import Topic  # noqa: E402

from ros2mobile_bridge.dds_output import DdsOutput, dds_config  # noqa: E402
from ros2mobile_bridge.dds_types import DISTROS, Types  # noqa: E402

DOMAIN = 143


@pytest.mark.parametrize("distro", DISTROS)
def test_every_stream_serializes(distro: str) -> None:
    factory = FakePublisherFactory()
    publish_all(factory)
    types = Types(distro, [EXAMPLE / "msgs"])
    for topic, name, _, _ in factory.created:
        for message in factory.publishers[topic].messages:
            sample = types.build(name, to_ros_layout(message))
            data = sample.serialize()
            assert types.cls(name).deserialize(data).serialize() == data


def test_msg_path_without_definitions(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="no <package>/msg"):
        Types("jazzy", [tmp_path])


def test_user_configuration_comes_between_defaults_and_options() -> None:
    config = dds_config(user="file:///mine.xml", peers=["10.0.0.2"])
    assert config.index("FragmentSize") < config.index("file:///mine.xml") < config.index("10.0.0.2")


def test_dds_uses_every_network_unless_told_which() -> None:
    found = [f"10.0.{i}.1" for i in range(6)]
    config = dds_config(addresses=found)
    assert [address in config for address in found] == [True] * 4 + [False] * 2
    assert found[0] not in dds_config(addresses=found, interface="wlan0")
    assert found[0] not in dds_config(addresses=found, localhost_only=True)
    assert found[0] not in dds_config(addresses=found, user="file:///mine.xml")


def test_a_peer_may_start_later() -> None:
    config = dds_config(peers=["10.0.0.2"])
    assert "<InitialLocatorPruneDelay>inf<" in config and "<SPDPInterval>5s<" in config


def test_publishes_over_dds(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    user = tmp_path / "cyclonedds.xml"
    user.write_text('<CycloneDDS><Domain Id="any"><Internal/></Domain></CycloneDDS>')
    monkeypatch.setenv("CYCLONEDDS_URI", user.as_uri())
    output = DdsOutput("test_bridge", domain_id=DOMAIN, localhost_only=True)
    try:
        types = output.types
        reader_side = DomainParticipant(DOMAIN)
        name = "sensor_msgs/msg/CompressedImage"
        reader = DataReader(
            reader_side,
            Topic(reader_side, "rt/c/compressed", types.cls(name)),
            # As ROS 2 nodes ask by default.
            qos=Qos(Policy.Reliability.Reliable(0)),
        )
        node = BridgeNode(output, {"camera": "/c"}, joy_timeout_s=0)
        received = []
        deadline = time.monotonic() + 10
        while not received and time.monotonic() < deadline:
            node.handle("camera", PAYLOADS["camera"])
            time.sleep(0.1)
            received = reader.take()
        assert bytes(received[0].data) == IMAGE
    finally:
        output.close()


@pytest.mark.parametrize("topic", ["/a//b", "/1", "a b", "/a/"])
def test_bad_topic_names_are_refused(topic: str) -> None:
    output = DdsOutput("test_bridge", domain_id=DOMAIN, localhost_only=True)
    try:
        with pytest.raises(ValueError, match="topic name"):
            output.create_publisher(
                topic, "std_msgs/msg/Float32", qos_profile="best_effort", queue_size=1
            )
    finally:
        output.close()


def test_unknown_interface_says_what_to_check() -> None:
    with pytest.raises(OutputUnavailable, match="--interface"):
        DdsOutput("test_bridge", domain_id=DOMAIN + 1, interface="nosuch0")
