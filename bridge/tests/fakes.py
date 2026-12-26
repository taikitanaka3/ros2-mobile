"""In-memory stand-ins for the ROS side of BridgeNode."""

from typing import Any


class FakePublisher:
    def __init__(self) -> None:
        self.messages: list[Any] = []

    def publish(self, message: Any) -> None:
        self.messages.append(message)


class FakePublisherFactory:
    def __init__(self) -> None:
        # One entry per create_publisher call.
        self.created: list[tuple[str, str, str, int]] = []
        self.publishers: dict[str, FakePublisher] = {}

    def create_publisher(
        self, topic: str, message_type: str, *, qos_profile: str, queue_size: int
    ) -> FakePublisher:
        self.created.append((topic, message_type, qos_profile, queue_size))
        return self.publishers.setdefault(topic, FakePublisher())
