import pytest
from fakes import FakePublisherFactory

from ros2mobile_bridge import cli
from ros2mobile_bridge.node import DEFAULT_TOPICS, ROS_MESSAGE_TYPES, BridgeNode


@pytest.mark.parametrize(
    "argv",
    [
        ["--transport", "webrtc"],
        ["--transport=zenoh"],
        ["--zenoh-endpoint", "tcp/127.0.0.1:7447"],
        ["--binding", "imu"],
        ["--all"],
    ],
)
def test_removed_options_say_so(argv: list[str], capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(SystemExit):
        cli.run(argv)
    assert "was removed" in capsys.readouterr().err


@pytest.mark.parametrize(
    "argv",
    [
        ["--only", "lidar"],
        ["--topic", "joy"],
        ["--topic", "lidar=/scan"],
        ["--only", "imu", "--topic", "joy=/joy"],
    ],
)
def test_bad_stream_options(argv: list[str]) -> None:
    with pytest.raises(SystemExit) as error:
        cli.run(argv)
    assert error.value.code == 2


def test_every_stream_is_published_by_default() -> None:
    assert set(DEFAULT_TOPICS) == set(ROS_MESSAGE_TYPES)
    assert DEFAULT_TOPICS["joy"] == "/ros2mobile/joy"
    assert DEFAULT_TOPICS["front_camera"] == "/ros2mobile/front_camera/image_raw"
    factory = FakePublisherFactory()
    BridgeNode(factory)
    # Camera publishers wait for the first frame.
    assert len(factory.created) == len(ROS_MESSAGE_TYPES) - 2
