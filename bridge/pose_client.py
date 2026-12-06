"""
pose_client.py - for the triangulation team (Aaron & Noah)

Drop this file next to your MCL / triangulation script and call send_pose() every time you have
a new position. That's the whole integration: the IoT bridge does the rest (map, car, dashboard).

    from pose_client import send_pose

    send_pose(x, y,                      # robot position, origin = bottom-left corner
              unit="mm",                 # "mm", "cm" or "m" - whatever you use
              rms=rms_error,             # optional: RMS range mismatch from least-squares
              predicted=False,           # True when MCL had no good fix and just predicted from velocity
              distances=[d1, d2, d3],    # optional: raw UWB range to each node, same order as nodes
              rssi=[r1, r2, r3],         # optional: signal strength per node, if the hardware gives it
              nodes=[[0, 0], [5000, 0], [2500, 4000]])   # optional: node positions (send once or every time)

If your script runs on a different laptop than the bridge, call set_bridge("192.168.x.x") first
(the bridge prints its address when it starts).

Run this file on its own to send a fake robot driving in a circle (handy for testing the dashboard):
    python pose_client.py
"""
import json
import math
import socket
import time

_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
_bridge = ("127.0.0.1", 4211)


def set_bridge(host, port=4211):
    """Send positions to a bridge on another computer."""
    global _bridge
    _bridge = (host, port)


def send_pose(x, y, unit="mm", rms=None, predicted=False, distances=None, rssi=None, nodes=None, h=None):
    msg = {"x": float(x), "y": float(y), "unit": unit, "pred": bool(predicted)}
    if h is not None:
        msg["h"] = float(h)
    if rms is not None:
        msg["rms"] = float(rms)
    if distances is not None:
        msg["d"] = [None if d is None else float(d) for d in distances]
    if rssi is not None:
        msg["rssi"] = list(rssi)
    if nodes is not None:
        msg["nodes"] = [[float(a), float(b)] for a, b in nodes]
    try:
        _sock.sendto(json.dumps(msg).encode(), _bridge)
    except OSError:
        pass   # never crash the triangulation script because the bridge isn't running


if __name__ == "__main__":
    nodes = [[0, 0], [4000, 0], [2000, 3500]]
    print("Sending a fake robot in a circle to", _bridge, "- Ctrl+C to stop")
    t0 = time.time()
    while True:
        t = time.time() - t0
        x, y = 2000 + 900 * math.cos(t / 4), 1500 + 900 * math.sin(t / 4)
        d = [math.hypot(x - a, y - b) for a, b in nodes]
        send_pose(x, y, unit="mm", rms=40, predicted=(int(t) % 15 > 12), distances=d, nodes=nodes)
        time.sleep(0.1)
