"""A device without orientation or a gyroscope leaves them out; ROS is told so."""

import io
import json
import time

import pytest
from fakes import FakePublisherFactory
from payloads import PAYLOADS

from ros2mobile_bridge.json_output import JsonOutput
from ros2mobile_bridge.node import BridgeNode
from ros2mobile_bridge.schema_validation import SchemaValidationError
from ros2mobile_bridge.transform import validate_and_transform

IMU = PAYLOADS["imu"]
BARE = {k: v for k, v in IMU.items() if k not in ("orientation", "angular_velocity")}
UNKNOWN = [-1.0] + [0.0] * 8  # sensor_msgs/Imu: there is no such estimate
IDENTITY = {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
ZERO = {"x": 0.0, "y": 0.0, "z": 0.0}


@pytest.mark.parametrize(
    "payload",
    [BARE, {**IMU, "orientation": None, "angular_velocity": None}],
    ids=["omitted", "null"],
)
def test_missing_values_are_marked(payload) -> None:
    message = validate_and_transform("imu", payload)
    assert message["orientation"] == IDENTITY
    assert message["orientation_covariance"] == UNKNOWN
    assert message["angular_velocity"] == ZERO
    assert message["angular_velocity_covariance"] == UNKNOWN
    assert "linear_acceleration_covariance" not in message


@pytest.mark.parametrize("missing", ["orientation", "angular_velocity"])
def test_each_is_optional_on_its_own(missing: str) -> None:
    message = validate_and_transform("imu", {**IMU, missing: None})
    other = {"orientation", "angular_velocity"} - {missing}
    assert f"{missing}_covariance" in message
    assert f"{other.pop()}_covariance" not in message


def test_a_full_payload_is_unchanged() -> None:
    assert set(validate_and_transform("imu", IMU)) == {
        "header", "orientation", "angular_velocity", "linear_acceleration"
    }


@pytest.mark.parametrize(
    "change",
    [
        {"orientation": {"x": 0.0}},
        {"orientation": {}},
        {"angular_velocity": {"x": 0.0, "y": 0.0}},
        {"orientation": "none"},
        {"linear_acceleration": None},
    ],
)
def test_partial_values_are_still_refused(change) -> None:
    with pytest.raises(SchemaValidationError):
        validate_and_transform("imu", {**IMU, **change})


def test_json_output_carries_the_mark() -> None:
    buffer = io.StringIO()
    output = JsonOutput(stream=buffer)
    try:
        BridgeNode(output, {"imu": "/imu"}).handle("imu", BARE)
    finally:
        output.close()
    assert json.loads(buffer.getvalue())["message"]["orientation_covariance"] == UNKNOWN


def test_rclpy_fields_are_assigned() -> None:
    from types import SimpleNamespace as N

    from ros2mobile_bridge.rclpy_output import _RosPublisherAdapter

    def message():
        return N(
            header=N(stamp=N(sec=0, nanosec=0), frame_id=""),
            orientation=N(x=0.0, y=0.0, z=0.0, w=1.0),
            angular_velocity=N(x=0.0, y=0.0, z=0.0),
            linear_acceleration=N(x=0.0, y=0.0, z=0.0),
            orientation_covariance=[0.0] * 9,
            angular_velocity_covariance=[0.0] * 9,
        )

    published = FakePublisherFactory().create_publisher("/i", "", qos_profile="", queue_size=1)
    _RosPublisherAdapter(published, message).publish(validate_and_transform("imu", BARE))
    assert published.messages[0].orientation_covariance == UNKNOWN
    assert published.messages[0].angular_velocity_covariance == UNKNOWN


def test_dds_delivers_the_covariance() -> None:
    pytest.importorskip("cyclonedds")
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.sub import DataReader
    from cyclonedds.topic import Topic

    from ros2mobile_bridge.dds_output import DdsOutput

    domain = 145
    output = DdsOutput("test_bridge", domain_id=domain, localhost_only=True)
    try:
        side = DomainParticipant(domain)
        cls = output.types.cls("sensor_msgs/msg/Imu")
        reader = DataReader(side, Topic(side, "rt/imu", cls))
        node = BridgeNode(output, {"imu": "/imu"}, default_qos_profile="reliable")
        received = []
        deadline = time.monotonic() + 10
        while not received and time.monotonic() < deadline:
            node.handle("imu", BARE)
            time.sleep(0.1)
            received = reader.take()
        assert list(received[0].orientation_covariance) == UNKNOWN
        assert list(received[0].angular_velocity_covariance) == UNKNOWN
        assert list(received[0].linear_acceleration_covariance) == [0.0] * 9
        assert received[0].orientation.w == 1.0
    finally:
        output.close()
