#!/usr/bin/env python3
"""listen_udp.py - print the pose messages hand_pose.py sends (and the starting point for the ROS node).

    python listen_udp.py            (listens on port 5005)
"""
import json
import socket
import sys

port = int(sys.argv[1]) if len(sys.argv) > 1 else 5005
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", port))
print(f"Listening on UDP port {port}. Ctrl+C to stop.")
while True:
    msg = json.loads(sock.recvfrom(65536)[0])
    if not msg["valid"]:
        print("hand not tracked")
    elif "pos" not in msg:
        print(f"holding still for baseline ... {int(msg['hold_progress'] * 100)}%")
    else:
        x, y, z = msg["pos"]
        qx, qy, qz, qw = msg["quat"]
        print(f"pos m [{x:+.3f} {y:+.3f} {z:+.3f}]  quat xyzw [{qx:+.3f} {qy:+.3f} {qz:+.3f} {qw:+.3f}]  "
              f"grip {msg['aperture'] * 1000:.0f} mm")
