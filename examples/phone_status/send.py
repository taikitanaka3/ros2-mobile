"""Stand in for a web client: send "status" messages to a bridge in local mode.

    python3 send.py http://<host-ip>:8787 <key>
"""

import asyncio
import json
import sys
import time
import urllib.request

from aiortc import RTCPeerConnection, RTCSessionDescription

from ros2mobile_bridge.webrtc import sign_sdp, verify_sdp


def post_offer(url: str, body: dict) -> dict:
    request = urllib.request.Request(
        url + "/offer", json.dumps(body).encode(), {"Content-Type": "application/json"}
    )
    with urllib.request.urlopen(request, timeout=30) as response:
        return json.load(response)


async def main(url: str, key: str) -> None:
    peer = RTCPeerConnection()
    channel = peer.createDataChannel("sensors", ordered=False, maxRetransmits=0)
    opened = asyncio.Event()
    channel.on("open", opened.set)
    await peer.setLocalDescription(await peer.createOffer())
    sdp = peer.localDescription.sdp
    answer = await asyncio.to_thread(
        post_offer, url, {"sdp": sdp, "mac": sign_sdp(key, "offer", sdp)}
    )
    if not verify_sdp(key, "answer", answer["sdp"], answer["mac"]):
        raise SystemExit("the answer is not from this bridge")
    await peer.setRemoteDescription(RTCSessionDescription(answer["sdp"], "answer"))
    await asyncio.wait_for(opened.wait(), 30)
    try:
        while channel.readyState == "open":
            payload = {
                "timestamp_ms": int(time.time() * 1000),
                "frame_id": "phone_link",
                "device": "example",
                "battery_level": 0.75,
                "charging": True,
            }
            channel.send(json.dumps({"stream": "status", "payload": payload}))
            await asyncio.sleep(0.5)
    finally:
        await peer.close()


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    try:
        asyncio.run(main(sys.argv[1].rstrip("/"), sys.argv[2]))
    except KeyboardInterrupt:
        pass
