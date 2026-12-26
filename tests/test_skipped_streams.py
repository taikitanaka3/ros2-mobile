"""A stream the bridge does not publish is reported, once per sender."""

import logging
from unittest.mock import MagicMock

from payloads import PAYLOADS

from ros2mobile_bridge.node import MAX_SKIPPED_REPORTS, BridgeNode


def test_reported_once_per_sender(caplog) -> None:
    caplog.set_level(logging.WARNING)
    node = BridgeNode(MagicMock(), {"joy": "/joy"})
    for _ in range(3):
        node.handle("joy", PAYLOADS["joy"])
        node.handle("gps", {})
        node.handle("nosuch\n", {})
    assert [r.getMessage() for r in caplog.records] == [
        "Not publishing stream='gps': it is not among the --only streams",
        "Not publishing stream='nosuch\\n': unknown stream",
    ]
    node.release()
    node.handle("gps", {})
    assert len(caplog.records) == 3


def test_names_made_up_by_the_sender_do_not_fill_the_log(caplog) -> None:
    caplog.set_level(logging.WARNING)
    node = BridgeNode(MagicMock(), {"joy": "/joy"})
    for i in range(MAX_SKIPPED_REPORTS * 3):
        node.handle(f"{i}" + "x" * 10_000, {})
    assert len(caplog.records) == MAX_SKIPPED_REPORTS
    assert max(len(r.getMessage()) for r in caplog.records) < 120
