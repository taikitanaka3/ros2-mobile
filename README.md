# ros2mobile

Stream a phone's sensors to ROS 2 from the browser, over WebRTC.

**[Documentation](https://taikitanaka3.github.io/ros2-mobile/)** | **[Privacy Policy](https://taikitanaka3.github.io/ros2-mobile/#/privacy-policy)**

```
Web client (phone) ──WebRTC──▶ receive ──▶ parse ──▶ publish ──▶ ROS 2 topics ──▶ RViz 2
                           └──────────────── bridge ─────────────┘
```

To write your own sender, see the [protocol](docs/protocol.md).

## Quick Start

You need ROS 2 (tested with Jazzy) on the host, and a compatible web client
(served at `https://<app>` below).

```bash
git clone https://github.com/taikitanaka3/ros2-mobile.git
cd ros2-mobile
source /opt/ros/jazzy/setup.bash
sudo apt install python3-venv
python3 -m venv --system-site-packages .venv   # keeps rclpy visible
. .venv/bin/activate
pip install -r bridge/requirements.txt
python3 -m bridge --app-url https://<app>
```

1. Put the phone and the host on the same network (WiFi or USB tethering; it
   does not need internet access).
2. Scan the QR code, or open a printed
   `https://<app>/?signal=http://<host-ip>:8787#key=<secret>` link. If several
   addresses are listed, use the one on the phone's network.
3. Press **Connect**, and allow access to the local network when the browser asks.

The page is loaded from the internet; in this default (local) mode, signaling and
sensor data stay on your network. The sensor data is peer to peer over UDP, so a
container needs host networking.

## Local mode options

The bridge listens for signaling on port 8787 of **every interface**, so anyone on
the network can reach it. Offers without a valid HMAC of the key are rejected and
failures are rate limited, without locking out a holder of the key. At most 16
connections are handled at once, and a request must arrive within 10 s. A new
connection replaces the current one once it is up. The key (also inside the link and QR code) lets its
holder publish to these topics, including `joy`. It is printed on the terminal,
so it also ends up in captured output such as `docker logs`.

| Option | Meaning |
|--------|---------|
| `--app-url URL` | Your web client, for the printed link and QR code (QR needs `segno`) |
| `--key KEY` | Fixed key, 26-128 letters/digits (also `ROS2MOBILE_KEY`); generated when omitted |
| `--signal-host HOST` | Signaling listen address (default `0.0.0.0`) |
| `--signal-port PORT` | Signaling port (default 8787) |
| `--allow-origin ORIGIN` | Web origin allowed to call it, `*` for any (default: that of `--app-url`, else any) |

If you open the web client at another address than `--app-url` (a preview
deployment, say), pass that origin with `--allow-origin`.

If the phone cannot reach the host over the network for signaling, an Android
phone on USB can use `adb reverse tcp:8787 tcp:8787` with the bridge URL
`http://localhost:8787`. `adb reverse` forwards TCP only and the sensor data is
UDP, so the phone and host must still be IP-reachable. A USB cable alone, without
WiFi or tethering, is not enough (aiortc offers no ICE-TCP candidates).

## Streams and topics

All streams are published by default. Use `--only STREAM` (repeatable) to publish
some of them and `--topic STREAM=ROS_TOPIC` (repeatable) to rename one:

```bash
python3 -m bridge --only imu --only joy --topic joy=/joy
```

| `STREAM` | ROS 2 Message Type | Default Topic |
|----------|--------------------|---------------|
| `imu` | `sensor_msgs/Imu` | `/ros2mobile/imu` |
| `gps` | `sensor_msgs/NavSatFix` | `/ros2mobile/gps` |
| `camera` | `sensor_msgs/CompressedImage` (JPEG/PNG) | `/ros2mobile/camera/image_raw/compressed` |
| `front_camera` | `sensor_msgs/CompressedImage` (JPEG/PNG) | `/ros2mobile/front_camera/image_raw/compressed` |
| `battery` | `sensor_msgs/BatteryState` | `/ros2mobile/battery` |
| `joy` | `sensor_msgs/Joy` | `/ros2mobile/joy` |
| `magnetometer` | `sensor_msgs/MagneticField` | `/ros2mobile/magnetometer` |
| `barometer` | `sensor_msgs/FluidPressure` | `/ros2mobile/barometer` |
| `infrared` | `sensor_msgs/Range` | `/ros2mobile/infrared` |
| `thermal` | `std_msgs/Float32` | `/ros2mobile/thermal` |

A phone browser typically provides the first six. The bridge also accepts the
others, in the format of [`bridge/schemas`](bridge/schemas).

Publisher QoS is set on the host with `--default-qos` (`best_effort` or
`reliable`, default `best_effort`) and `--queue-size` (default 10). Messages
cannot change it.

For camera topics, `--topic` sets the base name (`.../image_raw`): JPEG and PNG
frames are published on `<base>/compressed` and raw encodings as `Image` on
`<base>`. RViz needs `compressed_image_transport` to draw compressed frames
(`sudo apt install ros-jazzy-compressed-image-transport`).

## Joystick release

A `Joy` consumer keeps acting on the last message, and the browser may not be able
to send a final one (joystick turned off, browser killed, network lost). So if the
last joystick message had a stick or button held, the bridge publishes one neutral
`Joy` (all axes and buttons 0) when the connection closes or is replaced, or when
no joystick message arrives for `--joy-timeout` seconds (default 0.5; `0` turns
the whole feature off). The wait is stretched to three times the recent message
interval, up to 3 s, for slow joystick rates, and is 3 s until the rate is known.

This is a best-effort aid, not a safety stop: it does nothing if the bridge or its
host stops, or if the neutral message is lost on the ROS side (the default QoS is
best effort). The robot still needs its own command timeout, e.g. on `cmd_vel`,
and an emergency stop.

## Relay mode

For browsers that do not allow a page to reach the local network (such as iOS
Safari), signaling can go through the web client's relay API instead. Both the host and
the phone then need internet access for the connection setup.

```bash
python3 -m bridge --signaling-url https://<app>
```

Open the printed `https://<app>/?room=<id>#key=<secret>` link, or paste the
pairing code `<id>.<secret>` in the client's Relay mode.

| Option | Meaning |
|--------|---------|
| `--signaling-url URL` | Selects relay mode |
| `--room CODE` | Fixed pairing code `<id>.<secret>` (also `ROS2MOBILE_ROOM`); generated when omitted |
| `--poll-interval SEC` | Fast poll period (default 3, minimum 1) |

The host polls every 3 s for 5 minutes after start or disconnect, then every 10 s
(about 8,700 requests a day), and every 30 s while connected (about 2,900 a day).

## ICE options (both modes)

| Option | Meaning |
|--------|---------|
| `--ice-server URL` | STUN server, repeatable (default: none in local mode, `stun:stun.l.google.com:19302` in relay mode) |
| `--no-stun` | Local network candidates only |
| `--turn-url`, `--turn-username`, `--turn-credential` | Your own TURN server, e.g. coturn (credential also via `ROS2MOBILE_TURN_CREDENTIAL`) |

Connecting across different networks needs relay mode and usually a TURN server
you host yourself; none is provided.

## License

MIT — see [LICENSE](LICENSE) for details.
