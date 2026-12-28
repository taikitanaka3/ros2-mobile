"""The first address is the one in the QR code, so it has to be the likely one."""

import sys
from types import SimpleNamespace

import pytest
from fakes import FakePublisherFactory

from ros2mobile_bridge import cli, local_signaling
from ros2mobile_bridge.node import BridgeNode


def adapters(*pairs):
    return [
        SimpleNamespace(
            nice_name=name, ips=[SimpleNamespace(ip=address, is_IPv4=True)]
        )
        for name, address in pairs
    ]


@pytest.fixture
def network(monkeypatch):
    def use(route, *pairs):
        fake = SimpleNamespace(get_adapters=lambda: adapters(*pairs))
        monkeypatch.setitem(sys.modules, "ifaddr", fake)
        monkeypatch.setattr(local_signaling, "_routed_address", lambda: route)
        return local_signaling.lan_addresses()

    return use


WIFI = ("wlp2s0", "192.168.1.20")


@pytest.mark.parametrize(
    "name, address",
    [
        ("docker0", "172.17.0.1"),
        ("tailscale0", "100.101.102.103"),
        ("tun0", "10.8.0.2"),
        ("wg0", "10.9.0.2"),
        ("vmnet8", "172.16.5.1"),
        ("vEthernet (WSL)", "172.28.0.1"),
        ("podman0", "10.88.0.1"),
        ("nordlynx", "10.5.0.2"),
        ("cscotun0", "10.9.0.2"),
    ],
)
def test_virtual_networks_come_last(network, name, address) -> None:
    # Even when, as with a VPN, traffic is routed through them.
    assert network(address, (name, address), WIFI) == [WIFI[1], address]


def test_the_network_with_the_default_route_comes_first(network) -> None:
    lidar = ("eno1", "192.168.0.10")
    assert network(WIFI[1], lidar, WIFI) == [WIFI[1], lidar[1]]
    assert network(None, lidar, WIFI) == [lidar[1], WIFI[1]]


def test_the_routed_address_is_found_without_sending() -> None:
    address = local_signaling._routed_address()
    assert address is None or address.count(".") == 3


@pytest.mark.parametrize("found", [[], ["192.168.1.5"]])
def test_a_computer_without_a_network_says_so(monkeypatch, caplog, capsys, found) -> None:
    pytest.importorskip("aiortc")
    monkeypatch.setattr(cli, "lan_addresses", lambda: found)
    args = cli.build_parser().parse_args(["--signal-port", "0"])
    receiver = cli._create_local_receiver(args, BridgeNode(FakePublisherFactory(), {}))
    receiver.close()
    assert ("no network address" in caplog.text) == (not found)
    assert f"http://{found[0] if found else '127.0.0.1'}:" in capsys.readouterr().err
