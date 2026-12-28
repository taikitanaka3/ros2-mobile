"""Cyclone DDS stays on the addresses of its start, so a change has to be told."""

import logging

import pytest

pytest.importorskip("cyclonedds")

from ros2mobile_bridge import dds_output  # noqa: E402

A, B, DOCKER = "192.168.1.20", "10.0.0.5", "172.17.0.1"


@pytest.mark.parametrize(
    "before, now, expected",
    [
        ({A}, {A}, False),
        ({A}, {A, DOCKER}, False),  # another interface
        ({A}, set(), False),  # WiFi is away for a moment
        ({A}, {B}, True),
        ({A, DOCKER}, {B, DOCKER}, True),
        (set(), {A}, True),  # started before the network was up
    ],
)
def test_address_replaced(before, now, expected) -> None:
    assert dds_output.address_replaced(before, now) is expected


def test_a_change_is_told_once(monkeypatch, caplog) -> None:
    found = [A]
    monkeypatch.setattr(dds_output, "lan_addresses", lambda: found)
    monkeypatch.setattr(dds_output, "ADDRESS_CHECK_S", 0.0)
    caplog.set_level(logging.WARNING)
    output = dds_output.DdsOutput("address_change", interface="127.0.0.1")
    try:
        output._stop.set()  # so that _wait returns at once
        output._wait()
        assert not caplog.records
        found[:] = [B]
        output._wait()
        output._wait()
        (record,) = caplog.records
        assert "Restart the bridge" in record.getMessage()
    finally:
        output.close()
