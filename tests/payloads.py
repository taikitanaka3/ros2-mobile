"""One valid payload per built-in stream."""

import base64

HEAD = {"timestamp_ms": 1_700_000_000_123, "frame_id": "phone_link"}
XYZ = {"x": 1.0, "y": 2.0, "z": 3.0}
IMAGE = bytes(range(256)) * 4
_CAMERA = {"encoding": "jpeg", "width": 32, "height": 32, "data_base64": base64.b64encode(IMAGE).decode()}

PAYLOADS = {
    stream: {**HEAD, **data}
    for stream, data in {
        "imu": {
            "orientation": {**XYZ, "w": 0.5},
            "angular_velocity": XYZ,
            "linear_acceleration": XYZ,
        },
        "gps": {"latitude": 35.0, "longitude": 139.0, "altitude_m": 4.0},
        "battery": {"percentage": 0.5, "voltage_v": 4.0, "current_a": -0.5, "status": "full"},
        "camera": _CAMERA,
        "front_camera": {
            "encoding": "mono8", "width": 32, "height": 32, "data_base64": _CAMERA["data_base64"],
        },
        "joy": {"axes": [0.5, -1.0], "buttons": [1, 0]},
        "magnetometer": {"magnetic_field_ut": XYZ},
        "barometer": {"pressure_pa": 101325.0},
        "infrared": {"distance_cm": 3.0},
        "thermal": {"temperature_celsius": 36.5},
    }.items()
}
