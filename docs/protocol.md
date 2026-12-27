# Protocol

What a sender (a "web client" below) must implement to work with this bridge.

There is no version field. This document and [`ros2mobile_bridge/schemas`](https://github.com/taikitanaka3/ros2-mobile/tree/main/ros2mobile_bridge/schemas)
describe the bridge of the same commit: a change that breaks senders changes them
together. Schemas reject unknown properties, so do not add fields of your own.

## Connection

The web client creates a WebRTC offer and the bridge answers. There is no trickle
ICE: wait for candidate gathering to finish and send one complete SDP. SDP is
exchanged through [local signaling](#local-signaling) or a [relay](#relay).

The offerer creates the DataChannels. The bridge accepts any label; the
convention is:

| Label | Streams | Settings |
|-------|---------|----------|
| `sensors` | all but cameras | `ordered: false`, `maxRetransmits: 0` |
| `camera` | `camera`, `front_camera` | `ordered: false`, `maxPacketLifeTime: 300` |

The bridge serves one connection at a time. A new one replaces the current one
once it is up. The bridge then sends this UTF-8 string on the old connection's
`sensors` channel, once, and closes that connection about 300 ms later:

```json
{"type":"replaced"}
```

A client that gets it on its connection in use must not reconnect by itself, but
wait for the user; otherwise two clients keep taking over from each other. It is
the only message the bridge sends; ignore other `type` values. It is not sent when
the bridge stops or the connection fails, and as `sensors` does not retransmit,
it may be lost: the client then sees an ordinary disconnect.

## Messages

Each DataChannel message is one UTF-8 JSON object:

```json
{"stream": "joy", "payload": {"timestamp_ms": 1700000000000, "frame_id": "phone_joy", "axes": [0, 0]}}
```

`stream` is one of `imu`, `gps`, `battery`, `camera`, `front_camera`, `joy`,
`magnetometer`, `barometer`, `infrared`, `thermal`. `payload` must satisfy
[`ros2mobile_bridge/schemas/<stream>.schema.json`](https://github.com/taikitanaka3/ros2-mobile/tree/main/ros2mobile_bridge/schemas);
`front_camera` uses `camera.schema.json`. A device that cannot measure
`orientation` or `angular_velocity` in `imu` leaves the field out (or sends
`null`) instead of a made-up value; the bridge marks it in `sensor_msgs/Imu` with
-1 as the first element of its covariance. Likewise `altitude_m` in `gps` and
`voltage_v` and `current_a` in `battery` may be left out or `null`, and are
published as NaN. The bridge also sets the battery's temperature, charge and
capacities, which no field carries, to NaN. `timestamp_ms` is milliseconds since
the Unix epoch. `qos_profile` and `queue_depth` are accepted and ignored.

The channels are unordered, so the bridge drops a message whose time (with
`timestamp_offset_ms`) is older than one it already published on that stream and
connection, unless it is more than 2 s older or only such messages arrive for
0.3 s (the clock was set back).

`timestamp_ms` becomes `header.stamp` as it is, so keep the clock set
automatically. The bridge warns if it looks more than 1 s off, and with
`--sync-clock` adds the estimated offset to the stamps.

Numbers must be finite: `NaN`, `Infinity` and values too large for a double are
rejected.

Keep each message within the `a=max-message-size` of the answer (262144 bytes
with current aiortc); the bridge also drops messages over 1,000,000 characters.
Malformed or invalid messages are dropped without a reply, as are streams the
bridge was not started with.

`axes` in `joy` are positive to the left and up, as in ROS.

While a joystick stick or button is held, keep sending `joy` at a steady rate (at
least 1 Hz). Otherwise the bridge publishes a neutral message on your behalf; see
`--joy-timeout` in `ros2mobile-bridge --help`.

## Authentication

Both sides share a secret (26-128 letters and digits) that is never sent over
signaling. Each SDP is signed:

- algorithm: HMAC-SHA256
- key: the UTF-8 bytes of the secret string (not decoded)
- message: UTF-8 of `<kind>\n<sdp>`, where `<kind>` is `offer` or `answer`,
  `\n` is one line feed and `<sdp>` is exactly the string sent (CRLFs included)
- encoding: 64 lowercase hexadecimal characters

The client must verify the answer's MAC before applying it.

### Test vector

```json
{
  "key": "abcdefghijklmnopqrstuvwxyz",
  "sdp": "v=0\r\no=- 0 0 IN IP4 192.0.2.1\r\ns=-\r\nt=0 0\r\n",
  "offer_mac": "bc3081bbdaf4aa6332ed4409244d27b13cce9b5de9a57592bc8b516a8f7fd68e",
  "answer_mac": "ad56263a1b0f090be1d97eacdad24e20b29354a66cf8033a285ba443842d6187"
}
```

## Local signaling

`POST http://<host>:8787/offer` with `Content-Type: application/json` and at most
65536 bytes:

```json
{"sdp": "v=0...", "mac": "<offer MAC>"}
```

A `200` response is `{"sdp": "v=0...", "mac": "<answer MAC>"}`. Errors are
`{"error": "..."}`:

| Status | Meaning |
|--------|---------|
| 400 | Body is not JSON with `sdp` (starting `v=0`) and `mac` |
| 403 | Wrong key, or `Origin` not allowed |
| 404 | Not `/offer` |
| 409 | This offer was already used; make a new one |
| 411, 413 | `Content-Length` missing, or body empty or too large |
| 415 | Not `application/json` |
| 429 | Too many attempts; wait `Retry-After` seconds |
| 500, 503 | The bridge could not answer, or is not ready |

A request that has not arrived within 10 s, or beyond 16 concurrent connections,
is closed without a response.

`OPTIONS` answers CORS preflights. A browser can read responses only from an
allowed origin (`--allow-origin`, by default the origin of `--app-url`); a
refused origin therefore appears to a page as a network error. Requests without
`Origin` are allowed.

## Relay

A relay is an HTTP API that stores one SDP until the other side takes it. It does
not authenticate the SDP: the peers check `mac`. `<room>` is 10-64 letters and
digits. Paths are relative to the relay's base URL.

| Request | By | Meaning |
|---------|----|---------|
| `POST /api/signal/<room>/offer` | client | Store `{"id", "sdp", "mac"}`; `204` |
| `GET /api/signal/<room>/offer` | bridge | Take the offer: `200` with it, or `204` if none |
| `POST /api/signal/<room>/answer` | bridge | Store `{"id", "sdp", "mac"}` with the offer's `id`; `204` |
| `GET /api/signal/<room>/answer?id=<id>` | client | Take the answer: `200` with it, or `204` if none yet |

`id` is chosen by the client, 8-64 letters and digits, new for each attempt.
Entries are removed when taken and expire after 120 s. A body is at most 16384
bytes. Limits are 150 requests per minute for one IP address and 20 offers per
minute for one room; over them the relay answers `429` with `Retry-After`.

The bridge polls every 3 s for 5 minutes after start or disconnect, then every
10 s, and every 30 s while connected. A client should poll for the answer about
once a second and wait at least 45 s.

## Links

The bridge prints links for a client served at `<app>` (`--app-url` or
`--signaling-url`). The secret is in the fragment, which browsers do not send to
the server.

| Mode | Link |
|------|------|
| Local | `<app>/?signal=http://<host>:8787#key=<secret>` |
| Relay | `<app>/?room=<room>#key=<secret>` |

In relay mode the pairing code, `<room>.<secret>`, carries the same two values.
