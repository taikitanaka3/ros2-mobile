# ros2mobile

Stream your Android phone's sensors to ROS 2 in one command.

**[Documentation](https://taikitanaka3.github.io/ros2-mobile/)** | **[Privacy Policy](https://taikitanaka3.github.io/ros2-mobile/#/privacy-policy)**

```
Android Phone ──Zenoh──▶ Bridge Node ──▶ ROS 2 Topics ──▶ RViz 2
```

## Quick Start

```bash
git clone https://github.com/taikitanaka3/ros2-mobile.git
cd ros2mobile
cp .env.example .env
docker compose up
```

Install the **ROS2Mobile** app from Google Play, enter your host IP and port `7447`, then start streaming.

## Connection

### WiFi

Place the phone and the ROS 2 host on the same network. In the app, set the endpoint to `udp/<host-ip>:7447`.

### USB

```bash
adb reverse tcp:7447 tcp:7447
```

In the app, set the endpoint to `tcp/127.0.0.1:7447`.

## Web app (WebRTC)

ROS2Mobile Web (your own deployment, referred to below as `https://<app>`) sends
the sensors of a phone browser over WebRTC. It runs alongside the Zenoh path.
The page is loaded from the internet; in the default local mode, signaling and
sensor data stay on your network. With ROS 2 sourced on the host:

```bash
pip install -r bridge/requirements-webrtc.txt
python3 -m bridge --transport webrtc --app-url https://<app> --all
```

1. Put the phone and the host on the same network (WiFi or USB tethering; it
   does not need internet access).
2. Scan the QR code, or open a printed
   `https://<app>/?signal=http://<host-ip>:8787#key=<secret>` link. If several
   addresses are listed, use the one on the phone's network.
3. Press **Connect**, and allow access to the local network when the browser asks.

The bridge listens for signaling on port 8787 of **every interface**, so anyone on
the network can reach it. Offers without a valid HMAC of the key are rejected and
failures are rate limited. The key (also inside the link and QR code) lets its
holder publish to these topics, including `joy`. It is printed on the terminal,
so it also ends up in captured output such as `docker logs`.

| Option | Meaning |
|--------|---------|
| `--app-url URL` | Your web app, for the printed link and QR code (QR needs `segno`) |
| `--key KEY` | Fixed key, 26-128 letters/digits (also `ROS2MOBILE_KEY`); generated when omitted |
| `--signal-host HOST` | Signaling listen address (default `0.0.0.0`) |
| `--signal-port PORT` | Signaling port (default 8787) |
| `--allow-origin ORIGIN` | CORS origin allowed to call it (default any) |

If the phone cannot reach the host over the network for signaling, an Android
phone on USB can use `adb reverse tcp:8787 tcp:8787` with the bridge URL
`http://localhost:8787`. `adb reverse` forwards TCP only and the sensor data is
UDP, so the phone and host must still be IP-reachable. A USB cable alone, without
WiFi or tethering, is not enough (aiortc offers no ICE-TCP candidates).

### Joystick release

A `Joy` consumer keeps acting on the last message, and the browser may not be able
to send a final one (joystick turned off, browser killed, network lost). So if the
last joystick message had a stick or button held, the bridge publishes one neutral
`Joy` (all axes and buttons 0) when the connection closes or is replaced, or when
no joystick message arrives for `--joy-timeout` seconds (default 0.5; `0` turns
the whole feature off). The wait is stretched to three times the recent message
interval, up to 3 s, for slow joystick rates, and is 3 s until the rate is known.
This applies to WebRTC only.

This is a best-effort aid, not a safety stop: it does nothing if the bridge or its
host stops, or if the neutral message is lost on the ROS side (the default QoS is
best effort). The robot still needs its own command timeout, e.g. on `cmd_vel`,
and an emergency stop.

### Relay mode

For browsers that do not allow a page to reach the local network (such as iOS
Safari), signaling can go through the web app's API instead. Both the host and
the phone then need internet access for the connection setup.

```bash
python3 -m bridge --transport webrtc --signaling-url https://<app> --all
```

Open the printed `https://<app>/?room=<id>#key=<secret>` link, or paste the
pairing code `<id>.<secret>` in the web app's Relay mode.

| Option | Meaning |
|--------|---------|
| `--signaling-url URL` | Selects relay mode |
| `--room CODE` | Fixed pairing code `<id>.<secret>` (also `ROS2MOBILE_ROOM`); generated when omitted |
| `--poll-interval SEC` | Fast poll period (default 3, minimum 1) |

The host polls every 3 s for 5 minutes after start or disconnect, then every 10 s
(about 8,700 requests a day), and every 30 s while connected (about 2,900 a day).

### ICE options (both modes)

| Option | Meaning |
|--------|---------|
| `--ice-server URL` | STUN server, repeatable (default: none in local mode, `stun:stun.l.google.com:19302` in relay mode) |
| `--no-stun` | Local network candidates only |
| `--turn-url`, `--turn-username`, `--turn-credential` | Your own TURN server, e.g. coturn (credential also via `ROS2MOBILE_TURN_CREDENTIAL`) |

Connecting across different networks needs relay mode and usually a TURN server
you host yourself; none is provided. The Docker Compose setup above covers Zenoh
only.

## Supported Sensors

| Sensor | ROS 2 Message Type | Default Topic |
|--------|-------------------|---------------|
| IMU | `sensor_msgs/Imu` | `/ros2mobile/imu` |
| GPS | `sensor_msgs/NavSatFix` | `/ros2mobile/gps` |
| Camera | `sensor_msgs/CompressedImage` (JPEG/PNG) | `/ros2mobile/camera/image_raw/compressed` |
| Front Camera | `sensor_msgs/CompressedImage` (JPEG/PNG) | `/ros2mobile/front_camera/image_raw/compressed` |
| Battery | `sensor_msgs/BatteryState` | `/ros2mobile/battery` |
| Magnetometer | `sensor_msgs/MagneticField` | `/ros2mobile/magnetometer` |
| Barometer | `sensor_msgs/FluidPressure` | `/ros2mobile/barometer` |
| Joystick | `sensor_msgs/Joy` | `/ros2mobile/joy` |
| Infrared | `sensor_msgs/Range` | `/ros2mobile/infrared` |
| Thermal | `std_msgs/Float32` | `/ros2mobile/thermal` |

**Behaviour change:** JPEG and PNG frames, from the Android app as well as the
browser, are now published as `CompressedImage` on `<topic>/compressed` instead of
`Image` on `<topic>`. Raw encodings are still published as `Image` on `<topic>`.
The bundled RViz panels subscribe to both, and `android_dashboard.rviz` displays
the compressed topics. RViz needs `compressed_image_transport` to draw them
(`sudo apt install ros-jazzy-compressed-image-transport`). To display raw `Image`
frames instead, set the Image display's topic back to `.../image_raw`.

## License

MIT — see [LICENSE](LICENSE) for details.
