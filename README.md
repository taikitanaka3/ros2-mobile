# ros2mobile

Stream a phone's sensors to ROS 2 from the browser, over WebRTC.

**[Documentation](https://taikitanaka3.github.io/ros2-mobile/)** | **[Privacy Policy](https://taikitanaka3.github.io/ros2-mobile/#/privacy-policy)**

```
Web client (phone) ──WebRTC──▶ receive ──▶ parse ──▶ output ──▶ ROS 2 topics ──▶ RViz 2
                           └──────────────── bridge ─────────────┘
```

To write your own sender, see the [protocol](docs/protocol.md).

## Quick Start

The bridge needs **no ROS 2 installation**: it publishes over DDS itself. You need
[uv](https://docs.astral.sh/uv/) (or `pip`), Python 3.10 or later, and a
compatible web client (served at `https://<app>` below).

```bash
uvx --from git+https://github.com/taikitanaka3/ros2-mobile ros2mobile-bridge --app-url https://<app>
```

`uvx` looks for a newer version at every start, so it needs internet access. To
start the bridge without it, install it once beforehand:

```bash
uv tool install git+https://github.com/taikitanaka3/ros2-mobile
ros2mobile-bridge --app-url https://<app>
uv tool upgrade ros2mobile-bridge   # later, to update
```

On the ROS 2 side (Jazzy by default, `--ros-distro humble` for Humble) the topics
appear as they would from any other node. Nothing needs to be installed there.

1. Put the phone and the host on the same network (WiFi or USB tethering; it
   does not need internet access).
2. Scan the QR code, or open a printed
   `https://<app>/?signal=http://<host-ip>:8787#key=<secret>` link. If several
   addresses are listed, use the one on the phone's network.
3. Press **Connect**, and allow access to the local network when the browser asks.

The page is loaded from the internet; in this default (local) mode, signaling and
sensor data stay on your network. The sensor data is peer to peer over UDP, so a
container needs host networking.

## Outputs

`--output` chooses where the messages go; receiving and checking them is the same
for all three.

| `--output` | Needs | Use it for |
|------------|-------|------------|
| `dds` (default) | no ROS 2 | ROS 2 topics through Cyclone DDS |
| `rclpy` | a sourced ROS 2 | ROS 2 topics through rclpy, and platforms without a `cyclonedds` wheel |
| `json` | nothing else | one JSON line per message on standard output |

### `dds`

| Option | Meaning |
|--------|---------|
| `--ros-distro jazzy\|humble` | Distribution of the ROS 2 side (default `jazzy`) |
| `--ros-domain-id N` | DDS domain (default: `ROS_DOMAIN_ID`, else 0) |
| `--interface NAME\|IP` | Network interface (default: Cyclone DDS picks one) |
| `--localhost-only` | This machine only; also set by `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` or `ROS_LOCALHOST_ONLY=1` |
| `--peer IP` | Also look for ROS 2 at this address, repeatable, for networks without multicast |
| `--msg-path DIR` | Your own `.msg` types (see below) |

- The bridge sends large DDS fragments (`FragmentSize` 65000 B), without which
  Fast DDS, the ROS 2 default, loses most best-effort images. A `CYCLONEDDS_URI`
  of yours is applied on top of this, and the options above on top of it.
- `dds` stays on the network addresses of its start. If this computer changes network,
  the bridge says so in a warning; restart it.
- A reliable publisher never waits for a slow reader: a message that does not fit
  in its queue is dropped.
- The node shows up in `ros2 node list` with its topics. It has no parameters or
  services.
- If the topics do not show up, check the domain id and the firewall (DDS uses
  multicast and UDP ports from 7400 up), run `ros2 daemon stop`, and name the
  interface with `--interface`. A container needs host networking.
- On Linux the wheels are for x86_64 with glibc. There are none for Linux aarch64
  (Jetson, Raspberry Pi), so use `rclpy` there.

### `rclpy`

Uses the ROS 2 of the shell it runs in, so it goes into a virtual environment that
can see it:

```bash
source /opt/ros/jazzy/setup.bash               # or humble
sudo apt install python3-venv
python3 -m venv --system-site-packages .venv   # keeps rclpy visible
. .venv/bin/activate
pip install --upgrade pip                      # the one of Ubuntu 22.04 (Humble) is too old
pip install git+https://github.com/taikitanaka3/ros2-mobile
ros2mobile-bridge --output rclpy --app-url https://<app>
```

### `json`

```bash
uvx --from git+https://github.com/taikitanaka3/ros2-mobile ros2mobile-bridge --output json --app-url https://<app> > phone.jsonl
```

Each line is `{"topic": ..., "type": ..., "message": {...}}` with the field names
of the ROS message. Byte arrays (images) are written as `{"bytes": <length>}`;
`--json-full-data` writes `{"base64": ...}` instead. A value the phone cannot
measure (NaN in ROS) is written as `null`, because JSON has no NaN. The link, the
QR code and the log go to standard error.

## Your own messages

A plugin file adds streams: a name, a JSON schema, a conversion, a message type
and a topic. See [`examples/phone_status`](examples/phone_status).

```bash
git clone https://github.com/taikitanaka3/ros2-mobile.git
cd ros2-mobile
uv venv && uv pip install -e .
.venv/bin/ros2mobile-bridge --plugin examples/phone_status/plugin.py \
  --msg-path examples/phone_status/msgs
# in another terminal, with the address and key the bridge printed
.venv/bin/python examples/phone_status/send.py http://<host-ip>:8787 <key>
```

`--msg-path DIR` (for `dds`) reads every `<package>/msg/*.msg` under `DIR`, which
may use the standard types. With `rclpy`, build and source the package instead;
`json` needs no definition. The ROS 2 side needs the package built to read the
topic. A plugin is run as Python code with your rights: load only your own.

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
| `--app-url URL` | Your web client, for the printed link and QR code |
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
ros2mobile-bridge --only imu --only joy --topic joy=/joy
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
others, in the format of [`ros2mobile_bridge/schemas`](ros2mobile_bridge/schemas).

Publisher QoS is set on the host with `--default-qos` (`best_effort` or
`reliable`, default `best_effort`) and `--queue-size` (default 10). Messages
cannot change it.

For camera topics, `--topic` sets the base name (`.../image_raw`): JPEG and PNG
frames are published on `<base>/compressed` and raw encodings as `Image` on
`<base>`. RViz needs `compressed_image_transport` to draw compressed frames
(`sudo apt install ros-jazzy-compressed-image-transport`).

## Clocks

`header.stamp` is the phone's time. If it differs from the computer's by seconds,
`tf` and `message_filters` drop the data, so set both clocks automatically. The
bridge warns once per connection when they look more than 1 s apart.

With `--sync-clock` it adds the estimated difference to the published stamps.
The estimate is the smallest `reception time - timestamp` of the first second or
so of a connection (it includes the shortest network delay), is kept for that
connection, and is redone when either clock is set. It applies to `header.stamp`
in every output, plugin streams included; other time fields of a plugin's message
and messages without a header are left as they are.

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
ros2mobile-bridge --signaling-url https://<app>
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

## Development

```bash
uv venv && uv pip install -e '.[test]' && .venv/bin/pytest
```

`python3 -m ros2mobile_bridge` is the same as the `ros2mobile-bridge` command.

## License

MIT — see [LICENSE](LICENSE) for details. Dependencies keep their own licenses,
among them [Cyclone DDS Python](https://github.com/eclipse-cyclonedds/cyclonedds-python)
(EPL-2.0 or BSD-3-Clause) and [rosbags](https://gitlab.com/ternaris/rosbags)
(Apache-2.0).
