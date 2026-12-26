"""What a phone cannot measure reaches ROS as NaN, not as a reading of 0."""

import io
import json
import math
from types import SimpleNamespace

import pytest
from fakes import FakePublisherFactory
from payloads import PAYLOADS

from ros2mobile_bridge.json_output import JsonOutput
from ros2mobile_bridge.node import BridgeNode
from ros2mobile_bridge.output import to_ros_layout
from ros2mobile_bridge.schema_validation import SchemaValidationError
from ros2mobile_bridge.transform import validate_and_transform

GPS, BATTERY = PAYLOADS["gps"], PAYLOADS["battery"]
ALWAYS_UNKNOWN = ("temperature", "charge", "capacity", "design_capacity")


def without(payload, *keys):
    return {k: v for k, v in payload.items() if k not in keys}


@pytest.mark.parametrize(
    "payload",
    [without(GPS, "altitude_m"), {**GPS, "altitude_m": None}],
    ids=["omitted", "null"],
)
def test_gps_without_altitude(payload) -> None:
    assert math.isnan(validate_and_transform("gps", payload)["altitude"])


def test_an_altitude_of_zero_is_sea_level() -> None:
    assert validate_and_transform("gps", {**GPS, "altitude_m": 0})["altitude"] == 0.0


@pytest.mark.parametrize(
    "payload, voltage, current",
    [
        (without(BATTERY, "voltage_v", "current_a"), None, None),
        ({**BATTERY, "voltage_v": None, "current_a": None}, None, None),
        ({**BATTERY, "voltage_v": 0, "current_a": 0}, None, None),  # published page
        ({**BATTERY, "voltage_v": 0, "current_a": -0.5}, None, None),
        ({**BATTERY, "voltage_v": 4.0, "current_a": 0}, 4.0, 0.0),
        ({**BATTERY, "voltage_v": None, "current_a": -0.5}, None, -0.5),
        (without(BATTERY, "current_a"), 4.0, None),
    ],
)
def test_battery(payload, voltage, current) -> None:
    message = validate_and_transform("battery", payload)
    for name, expected in (("voltage", voltage), ("current", current)):
        if expected is None:
            assert math.isnan(message[name])
        else:
            assert message[name] == expected
    assert all(math.isnan(message[name]) for name in ALWAYS_UNKNOWN)
    assert message["present"] is True


@pytest.mark.parametrize(
    "stream, field", [("gps", "altitude_m"), ("battery", "voltage_v"), ("battery", "current_a")]
)
@pytest.mark.parametrize("value", [float("nan"), float("inf"), "4"])
def test_incoming_values_are_still_checked(stream, field, value) -> None:
    with pytest.raises(SchemaValidationError):
        validate_and_transform(stream, {**PAYLOADS[stream], field: value})


def test_json_writes_null_for_nan() -> None:
    buffer = io.StringIO()
    output = JsonOutput(stream=buffer)
    try:
        node = BridgeNode(output, {"gps": "/gps", "battery": "/battery"})
        node.handle("gps", without(GPS, "altitude_m"))
        node.handle("battery", {**BATTERY, "voltage_v": 0, "current_a": 0})
        output.write({"nested": [float("nan"), (float("-inf"), 1.5)], "data": b"ab"})
    finally:
        output.close()

    def refuse(constant: str):
        raise AssertionError(f"not JSON: {constant}")

    gps, battery, other = (
        json.loads(line, parse_constant=refuse) for line in buffer.getvalue().splitlines()
    )
    assert gps["message"]["altitude"] is None
    assert battery["message"]["voltage"] is None
    assert battery["message"]["temperature"] is None
    assert battery["message"]["percentage"] == BATTERY["percentage"]
    assert other == {"nested": [None, [None, 1.5]], "data": {"bytes": 2}}


def test_rclpy_fields_are_assigned() -> None:
    from ros2mobile_bridge.rclpy_output import _RosPublisherAdapter

    def battery():
        fields = ("percentage", "voltage", "current", "power_supply_status", "present")
        return SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id=""),
            **{name: 0 for name in fields + ALWAYS_UNKNOWN},
        )

    published = FakePublisherFactory().create_publisher("/b", "", qos_profile="", queue_size=1)
    message = validate_and_transform("battery", without(BATTERY, "voltage_v"))
    _RosPublisherAdapter(published, battery).publish(message)
    assert math.isnan(published.messages[0].voltage) and published.messages[0].present


@pytest.mark.parametrize("distro", ["jazzy", "humble"])
def test_dds_types_carry_nan(distro: str) -> None:
    pytest.importorskip("cyclonedds")
    from ros2mobile_bridge.dds_types import Types

    types = Types(distro)
    for name, stream, payload, unknown in (
        ("sensor_msgs/msg/NavSatFix", "gps", without(GPS, "altitude_m"), ("altitude",)),
        (
            "sensor_msgs/msg/BatteryState",
            "battery",
            without(BATTERY, "voltage_v", "current_a"),
            ("voltage", "current", *ALWAYS_UNKNOWN),
        ),
    ):
        message = to_ros_layout(validate_and_transform(stream, payload))
        sample = types.cls(name).deserialize(types.build(name, message).serialize())
        assert all(math.isnan(getattr(sample, field)) for field in unknown)
