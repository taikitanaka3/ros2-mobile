# ros2mobile

Stream a phone's sensors to ROS 2 from the browser, over WebRTC.

```
phone browser ──WebRTC, same network──▶ bridge ──▶ ROS 2 topics
```

This repository holds the bridge. ROS 2 does not have to be installed where it runs.

## Use

With [uv](https://docs.astral.sh/uv/) and Git installed:

```bash
uvx --from git+https://github.com/taikitanaka3/ros2-mobile ros2mobile-bridge --app-url https://<app>
```

`https://<app>` is the web client you open on the phone. Scan the printed QR code
there and connect. Its help page has the full guide; `--help` lists every option.

Keep the QR code private: its key lets anyone on the network publish to your
topics, including `joy`. The bridge sends a neutral `Joy` when the phone is lost,
but that is no safety stop: the robot needs its own command timeout and emergency
stop.

## Outputs

| `--output` | Publishes |
|------------|-----------|
| `dds` (default) | ROS 2 topics, without ROS 2 (no wheels for ARM Linux) |
| `rclpy` | ROS 2 topics, through a sourced ROS 2 |
| `json` | one JSON line per message, on standard output |

## Extend

- Your own messages: a plugin file, see [`examples/phone_status`](examples/phone_status).
- Your own sender: see the [protocol](docs/protocol.md).

```bash
uv venv && uv pip install -e '.[test]' && .venv/bin/pytest
```

## License

MIT, see [LICENSE](LICENSE). Dependencies keep their own licenses, among them
[Cyclone DDS Python](https://github.com/eclipse-cyclonedds/cyclonedds-python)
(EPL-2.0 or BSD-3-Clause) and [rosbags](https://gitlab.com/ternaris/rosbags)
(Apache-2.0).
