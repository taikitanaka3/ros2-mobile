# ros2mobile

Turn your Android phone into a ROS 2 sensor hub.

```
  Android Phone              ROS 2 Host
 ┌──────────────┐      ┌─────────────────────┐
 │  ROS2Mobile  │      │   Zenoh Router      │
 │  (10 sensors)│─────▶│   Bridge Node       │──▶ ROS 2 Topics
 │              │Zenoh │   RViz 2 Plugin     │──▶ Visualization
 └──────────────┘      └─────────────────────┘
       WiFi / USB              docker compose up
```

## Quick Start

```bash
git clone https://github.com/taikitanaka3/ros2-mobile.git
cd ros2mobile
cp .env.example .env
docker compose up
```

Install **ROS2Mobile** from Google Play, connect to your host, then start streaming.

### WiFi

Place the phone and host on the same network. In the app, set the endpoint to `udp/<host-ip>:7447`.

### USB

```bash
adb reverse tcp:7447 tcp:7447
```

In the app, set the endpoint to `tcp/127.0.0.1:7447`. No shared WiFi needed.

### Browser (WebRTC)

No app install: the phone opens your own ROS2Mobile Web deployment
(`https://<app>`). Signaling and data stay on the local network. On the host, with
ROS 2 sourced:

```bash
pip install -r bridge/requirements-webrtc.txt
python3 -m bridge --transport webrtc --app-url https://<app> --all
```

With the phone on the same network, scan the QR code (or open the printed link),
press **Connect** and allow local network access. Keep the link private: its key
lets anyone on the network publish to your topics.

For browsers without local network access, such as iOS Safari, add
`--signaling-url https://<app>` to pair through the web app instead. All options
are listed in the repository README.

Camera frames (JPEG/PNG, from either app) are published as
`sensor_msgs/CompressedImage` on `.../image_raw/compressed`. This changed: they
were previously declared as `Image` on `.../image_raw`. To see them in RViz,
install `ros-jazzy-compressed-image-transport`.

### Verify

```bash
ros2 topic list
ros2 topic echo /ros2mobile/imu --once
```
