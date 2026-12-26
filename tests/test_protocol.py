"""docs/protocol.md must stay true: other people build senders from it."""

import json
import re
from pathlib import Path

from ros2mobile_bridge import local_signaling, webrtc
from ros2mobile_bridge.node import ROS_MESSAGE_TYPES

DOC = (Path(__file__).resolve().parents[1] / "docs" / "protocol.md").read_text("utf-8")


def test_hmac_vector() -> None:
    block = DOC.split("### Test vector")[1].split("```json")[1].split("```")[0]
    vector = json.loads(block)
    for kind in ("offer", "answer"):
        expected = vector[f"{kind}_mac"]
        assert webrtc.sign_sdp(vector["key"], kind, vector["sdp"]) == expected
    assert webrtc.SECRET_PATTERN.fullmatch(vector["key"])


def test_streams_and_limits() -> None:
    listed = DOC.split("`stream` is one of")[1].split("`payload`")[0]
    assert set(re.findall(r"`(\w+)`", listed)) == set(ROS_MESSAGE_TYPES)
    assert f"{webrtc.MAX_MESSAGE_CHARS:,} characters" in DOC
    assert f"{local_signaling.MAX_BODY_BYTES} bytes" in DOC
    assert f":{local_signaling.DEFAULT_SIGNAL_PORT}/offer" in DOC
    assert f"beyond {local_signaling.MAX_CONNECTIONS} concurrent" in DOC
    assert f"within {local_signaling.REQUEST_DEADLINE_S:g} s" in DOC
