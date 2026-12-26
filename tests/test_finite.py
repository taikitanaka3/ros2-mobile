"""Only finite numbers may reach ROS. JSON parsers accept NaN and 1e999."""

import asyncio
import json
from typing import Any

import pytest
from fakes import FakePublisherFactory

from ros2mobile_bridge.node import BridgeNode
from ros2mobile_bridge.schema_validation import SchemaValidationError, load_schema
from ros2mobile_bridge.transform import validate_and_transform
from ros2mobile_bridge.webrtc import RelayWebRtcReceiver, SignalingClient, generate_pairing_code

# As they can appear in a message. The last two overflow a float.
BAD = ["NaN", "Infinity", "-Infinity", "1e999", "-1e999", "1" + "0" * 400, "-1" + "0" * 400]
MARK = 123454321


def _sample(schema: dict[str, Any]) -> Any:
    """A valid value for every property of a schema."""
    if "enum" in schema:
        return schema["enum"][0]
    kind = schema.get("type")
    kind = kind[0] if isinstance(kind, list) else kind
    if kind == "object":
        return {k: _sample(v) for k, v in schema.get("properties", {}).items()}
    if kind == "array":
        return [_sample(schema["items"])] * max(schema.get("minItems", 1), 1)
    if kind == "string":
        return "A" * 8
    return max(schema.get("minimum", 0), 0)


def _numbers(value: Any, path: tuple = ()) -> list[tuple]:
    if isinstance(value, dict):
        return [p for k, v in value.items() for p in _numbers(v, (*path, k))]
    if isinstance(value, list):
        return [p for i, v in enumerate(value) for p in _numbers(v, (*path, i))]
    return [path] if isinstance(value, (int, float)) else []


STREAMS = ["imu", "gps", "battery", "camera", "joy", "magnetometer", "barometer",
           "infrared", "thermal"]


@pytest.mark.parametrize("stream", STREAMS)
def test_every_number_must_be_finite(stream: str) -> None:
    valid = _sample({**load_schema(stream), "type": "object"})
    valid.pop("qos_profile", None)
    valid.pop("queue_depth", None)
    validate_and_transform(stream, valid)  # the sample itself is accepted
    paths = _numbers(valid)
    assert paths
    accepted = []
    for path in paths:
        payload = json.loads(json.dumps(valid))
        target = payload
        for key in path[:-1]:
            target = target[key]
        target[path[-1]] = MARK
        text = json.dumps(payload)
        for bad in BAD:
            try:
                validate_and_transform(stream, json.loads(text.replace(str(MARK), bad)))
            except SchemaValidationError:
                continue
            except Exception as exc:  # not the ordinary validation error
                accepted.append((path, bad[:10], type(exc).__name__))
                continue
            accepted.append((path, bad[:10], "accepted"))
    assert not accepted


def test_a_bad_number_does_not_stop_or_disturb_anything() -> None:
    factory = FakePublisherFactory()
    node = BridgeNode(factory, {"joy": "/joy"}, joy_timeout_s=0.3)
    receiver = RelayWebRtcReceiver(
        node.handle, SignalingClient("http://localhost:1", generate_pairing_code())
    )
    messages = factory.publishers["/joy"].messages
    held = '{"stream":"joy","payload":{"timestamp_ms":1000,"frame_id":"j","axes":[0,1]}}'

    async def run() -> None:
        receiver.dispatch(held)
        await asyncio.sleep(0.05)
        for axis in BAD:
            # A rest position in all but one axis must not count as a release.
            receiver.dispatch(held.replace("[0,1]", f"[0,{axis}]"))
        receiver.dispatch(held.replace("1000", "1e999"))
        assert len(messages) == 1
        receiver.dispatch(held)
        assert len(messages) == 2
        await asyncio.sleep(3.3)

    asyncio.run(run())
    assert [m["axes"] for m in messages] == [[0.0, 1.0], [0.0, 1.0], [0.0, 0.0]]
