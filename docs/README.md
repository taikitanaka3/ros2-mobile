# ros2mobile

Use a phone's browser as a ROS 2 sensor hub.

```
  Phone browser                      ROS 2 Host
 ┌───────────────┐             ┌─────────────────────┐
 │  Web client   │───WebRTC───▶│   Bridge            │──▶ ROS 2 Topics
 │               │             │   RViz 2 Plugin     │──▶ Visualization
 └───────────────┘             └─────────────────────┘
          same network (WiFi or USB tethering)
```

## Quick Start

No app install: the phone opens a compatible web client (`https://<app>`; to
write one, see the [protocol](protocol.md)). On the host, with ROS 2 (tested with Jazzy):

```bash
git clone https://github.com/taikitanaka3/ros2-mobile.git
cd ros2-mobile
source /opt/ros/jazzy/setup.bash
sudo apt install python3-venv
python3 -m venv --system-site-packages .venv
. .venv/bin/activate
pip install -r bridge/requirements.txt
python3 -m bridge --app-url https://<app>
```

With the phone on the same network, scan the QR code (or open the printed link),
press **Connect** and allow local network access. Keep the link private: its key
lets anyone on the network publish to your topics.

For browsers without local network access, such as iOS Safari, add
`--signaling-url https://<app>` to pair through the client's relay instead. All options
are listed in the [repository README](https://github.com/taikitanaka3/ros2-mobile#readme).

Camera frames (JPEG/PNG) are published as `sensor_msgs/CompressedImage` on
`.../image_raw/compressed`. To see them in RViz, install
`ros-jazzy-compressed-image-transport`.

### Verify

```bash
ros2 topic list
ros2 topic echo /ros2mobile/imu --once
```
