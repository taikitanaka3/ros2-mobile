"""The channels are unordered: a late message must not follow a newer one."""

import pytest
from fakes import FakePublisherFactory
from payloads import PAYLOADS

from ros2mobile_bridge.node import BridgeNode
from ros2mobile_bridge.streams import Stream

T = 1_700_000_000_000


def joy(stamp: int, value: float, **extra) -> dict:
    return {"timestamp_ms": stamp, "frame_id": "j", "axes": [value, value], **extra}


def make(**options):
    factory = FakePublisherFactory()
    node = BridgeNode(factory, {"joy": "/joy", "thermal": "/t"}, **options)
    return node, factory.publishers["/joy"].messages, factory.publishers["/t"].messages


def stamps(messages) -> list[int]:
    return [m["header"]["stamp_ms"] - T for m in messages]


def send(node, *offsets: int) -> None:
    for offset in offsets:
        node.handle("joy", joy(T + offset, 0.0))


def test_late_message_is_dropped_and_equal_time_passes() -> None:
    node, messages, _ = make(joy_timeout_s=0)
    node.handle("joy", joy(T + 1000, 1.0))
    node.handle("joy", joy(T + 1100, 0.0))
    node.handle("joy", joy(T + 1050, 1.0))  # sent before the release
    send(node, 1100)
    assert stamps(messages) == [1000, 1100, 1100]
    assert messages[-1]["axes"] == [0.0, 0.0]


def test_offset_is_part_of_the_time() -> None:
    node, messages, _ = make(joy_timeout_s=0)
    node.handle("joy", joy(T, 0.0, timestamp_offset_ms=500))
    node.handle("joy", joy(T + 400, 0.0))
    node.handle("joy", joy(T + 600, 0.0))
    assert stamps(messages) == [500, 600]


def test_streams_are_ordered_separately_also_without_a_header() -> None:
    node, messages, temperatures = make(joy_timeout_s=0)
    send(node, 5000)
    for offset, value in ((100, 1.0), (50, 2.0), (200, 3.0)):
        node.handle("thermal", {**PAYLOADS["thermal"], "timestamp_ms": T + offset, "temperature_celsius": value})
    assert [m["data"] for m in temperatures] == [1.0, 3.0]


@pytest.mark.parametrize("back, accepted", [(2000, False), (2001, True)])
def test_a_clock_set_back_is_followed(back: int, accepted: bool) -> None:
    node, messages, _ = make(joy_timeout_s=0)
    send(node, 10_000, 10_000 - back)
    assert len(messages) == 1 + accepted
    send(node, 10_001 - back)
    assert len(messages) == 1 + 2 * accepted


def test_one_message_from_the_future_does_not_block_the_stream() -> None:
    node, messages, _ = make(joy_timeout_s=0)
    send(node, 0, 3_600_000, 100, 200)
    assert stamps(messages) == [0, 3_600_000, 100, 200]


def test_a_rejected_payload_does_not_move_the_time() -> None:
    node, messages, _ = make(joy_timeout_s=0)
    send(node, 0)
    node.handle("joy", {"timestamp_ms": T + 1000, "frame_id": "j", "axes": "bad"})
    send(node, 500)
    assert stamps(messages) == [0, 500]


def test_a_new_connection_starts_over() -> None:
    node, messages, _ = make(joy_timeout_s=0)
    send(node, 1000)
    node.release()
    send(node, 500)
    assert stamps(messages) == [1000, 500]


def test_late_input_does_not_undo_the_watchdogs_neutral() -> None:
    node, messages, _ = make()
    node.handle("joy", joy(T, 1.0))
    node._joy_watchdog.flush()  # as after silence
    assert messages[-1]["axes"] == [0.0, 0.0]
    neutral = stamps(messages)[-1]
    node.handle("joy", joy(T + neutral - 1, 1.0))
    node.handle("joy", joy(T, 1.0))
    assert len(messages) == 2
    node.handle("joy", joy(T + neutral, 1.0))  # input made since then
    assert messages[-1]["axes"] == [1.0, 1.0]


@pytest.mark.parametrize("stamp", [None, "now", 1.5, True])
def test_plugin_without_an_integer_time_is_left_alone(stamp) -> None:
    plugin = Stream("note", "std_msgs/msg/Float32", "/n", {"type": "object"}, lambda p: {"data": p["v"]})
    factory = FakePublisherFactory()
    node = BridgeNode(factory, {"note": "/n"}, plugins=[plugin])
    extra = {} if stamp is None else {"timestamp_ms": stamp}
    node.handle("note", {"v": 1.0, "timestamp_ms": 9000})
    node.handle("note", {"v": 2.0, **extra})
    assert [m["data"] for m in factory.publishers["/n"].messages] == [1.0, 2.0]


def test_a_clock_set_back_a_little_holds_a_stream_up_only_briefly(monkeypatch) -> None:
    now = [100.0]
    monkeypatch.setattr("ros2mobile_bridge.node.time.monotonic", lambda: now[0])
    node, published, _ = make()
    send(node, 0, 50)
    for i in range(20):  # 1.5 s back, at 25 Hz
        now[0] += 0.04
        send(node, -1450 + 40 * i)
    assert len(published) == 2 + 12
    assert stamps(published)[2:4] == [-1130, -1090]


def test_late_messages_between_good_ones_stay_dropped(monkeypatch) -> None:
    now = [100.0]
    monkeypatch.setattr("ros2mobile_bridge.node.time.monotonic", lambda: now[0])
    node, published, _ = make()
    for i in range(20):
        now[0] += 0.2
        send(node, 200 * i, 200 * i - 100)
    assert stamps(published) == [200 * i for i in range(20)]
