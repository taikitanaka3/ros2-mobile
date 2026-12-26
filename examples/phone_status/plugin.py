"""An extra stream, "status", published as my_robot_msgs/msg/PhoneStatus."""

from ros2mobile_bridge.streams import Stream, header

STREAMS = [
    Stream(
        name="status",
        message_type="my_robot_msgs/msg/PhoneStatus",
        topic="/ros2mobile/status",
        schema={
            "type": "object",
            "additionalProperties": False,
            # header() takes the two header fields from the payload.
            "required": ["timestamp_ms", "frame_id", "device", "battery_level", "charging"],
            "properties": {
                "timestamp_ms": {"type": "integer", "minimum": 0},
                "frame_id": {"type": "string", "maxLength": 128},
                "device": {"type": "string", "maxLength": 64},
                "battery_level": {"type": "number", "minimum": 0, "maximum": 1},
                "charging": {"type": "boolean"},
            },
        },
        convert=lambda payload: {
            "header": header(payload),
            "device": payload["device"],
            "battery_level": float(payload["battery_level"]),
            "charging": payload["charging"],
        },
    )
]
