"""A phone whose clock is off: the host says so, and can correct the stamps."""

import logging
from types import SimpleNamespace

import pytest
from fakes import FakePublisherFactory
from payloads import PAYLOADS

from ros2mobile_bridge import clock
from ros2mobile_bridge.cli import build_parser
from ros2mobile_bridge.node import BridgeNode

T = 1_700_000_000_000  # host time at the start, ms


class Host:
    """The host's wall and monotonic clocks."""

    def __init__(self, monkeypatch: pytest.MonkeyPatch) -> None:
        self.now = 0  # ms since the start
        self.step = 0  # how far the wall clock was set
        monkeypatch.setattr(
            clock,
            "time",
            SimpleNamespace(
                time=lambda: (T + self.now + self.step) / 1000,
                monotonic=lambda: self.now / 1000,
            ),
        )


@pytest.fixture
def host(monkeypatch: pytest.MonkeyPatch) -> Host:
    return Host(monkeypatch)


def make(**options):
    factory = FakePublisherFactory()
    node = BridgeNode(factory, {"imu": "/imu", "gps": "/gps", "joy": "/joy"}, **options)
    return node, factory


def send(node, host, stream, ahead=0, delay=20, count=1, period=100, age=0):
    """Messages from a phone ``ahead`` ms fast, arriving ``delay`` ms after."""
    for _ in range(count):
        host.now += period
        stamp = T + host.now - delay - age + ahead
        node.handle(stream, {**PAYLOADS[stream], "timestamp_ms": stamp})


def errors(factory, topic="/imu") -> list[int]:
    """The published stamps, ms."""
    return [m["header"]["stamp_ms"] for m in factory.publishers[topic].messages]


def warnings(caplog) -> list[str]:
    return [r.getMessage() for r in caplog.records if "clock" in r.getMessage()]


@pytest.mark.parametrize("ahead, word", [(5000, "ahead of"), (-5000, "behind")])
def test_a_wrong_clock_is_reported_once(host, caplog, ahead, word) -> None:
    node, factory = make()
    send(node, host, "imu", ahead)
    assert warnings(caplog) == []  # not decided by the first message
    send(node, host, "imu", ahead, count=50)
    (text,) = warnings(caplog)
    assert f"5.0 s {word}" in text and "--sync-clock" in text
    # The stamps stay the phone's.
    assert errors(factory)[-1] == T + host.now - 20 + ahead


@pytest.mark.parametrize("ahead", [0, 900, -900])
def test_a_good_clock_is_not_reported(host, caplog, ahead) -> None:
    node, _ = make()
    send(node, host, "imu", ahead, count=50)
    assert warnings(caplog) == []


def test_late_and_old_data_do_not_count(host, caplog) -> None:
    node, _ = make()
    send(node, host, "gps", age=30_000)  # an old fix comes first
    send(node, host, "imu", delay=3000)
    send(node, host, "imu", count=30)
    send(node, host, "imu", delay=1500, period=2000)
    assert warnings(caplog) == []


def test_a_new_connection_is_estimated_anew(host, caplog) -> None:
    caplog.set_level(logging.INFO)
    node, factory = make(sync_clock=True)
    send(node, host, "imu", 5000, count=20)
    node.release()
    send(node, host, "imu", -7000, count=20)
    told = [r.getMessage() for r in caplog.records if "Phone clock" in r.getMessage()]
    assert [text.split()[3] for text in told] == ["5.0", "7.0"]
    assert {r.levelname for r in caplog.records} == {"INFO"}  # corrected, so nothing for the user to do
    assert errors(factory)[-1] == T + host.now - 20 + 20


@pytest.mark.parametrize("ahead", [5000, -5000])
def test_sync_clock_moves_the_stamps_to_the_host(host, ahead) -> None:
    node, factory = make(sync_clock=True)
    send(node, host, "imu", ahead, delay=300)  # a slow start
    send(node, host, "imu", ahead, count=30)
    stamps = errors(factory)
    assert stamps == sorted(stamps)
    assert abs(stamps[-1] - (T + host.now)) <= 1
    # Fixed after the first moments: later delays show in the stamps.
    send(node, host, "imu", ahead, delay=500, period=600)
    assert abs(errors(factory)[-1] - (T + host.now - 480)) <= 1


@pytest.mark.parametrize("change", [60_000, -60_000])
@pytest.mark.parametrize("who", ["phone", "host"])
def test_sync_clock_follows_a_clock_that_is_set(host, who, change) -> None:
    node, factory = make(sync_clock=True)
    send(node, host, "imu", count=20)
    ahead = 0
    if who == "phone":
        ahead = change
    else:
        host.step = change
    send(node, host, "imu", ahead, count=20)
    assert abs(errors(factory)[-1] - (T + host.now + host.step)) <= 1


def test_sync_clock_corrects_the_watchdogs_neutral_too(host) -> None:
    node, factory = make(sync_clock=True)
    send(node, host, "joy", 5000, count=20)
    node.release()
    held, neutral = factory.publishers["/joy"].messages[-2:]
    assert neutral["axes"] == [0.0] * len(neutral["axes"])
    assert 0 <= neutral["header"]["stamp_ms"] - held["header"]["stamp_ms"] < 1000


def test_option() -> None:
    assert build_parser().parse_args([]).sync_clock is False
    assert build_parser().parse_args(["--sync-clock"]).sync_clock is True


@pytest.mark.parametrize("ppm", [50, -50])
def test_sync_clock_follows_clocks_that_drift_apart(host, ppm) -> None:
    node, factory = make(sync_clock=True)
    for i in range(3600):  # one message a second for an hour
        send(node, host, "imu", ahead=5000 + round(i * ppm / 1000), period=1000)
    assert abs(errors(factory)[-1] - (T + host.now)) <= 2


def test_sync_clock_is_hardly_moved_by_a_minute_of_late_data(host) -> None:
    node, factory = make(sync_clock=True)
    send(node, host, "imu", count=50)
    send(node, host, "imu", delay=400, count=600)
    # Sent 400 ms ago; the first 20 ms cannot be told from the clocks' offset.
    assert abs(errors(factory)[-1] - (T + host.now - 380)) <= 6
