#!/usr/bin/env python3
"""
fake_hand.py - pretends to be hand_pose.py: sends made-up hand poses over UDP. No cameras needed.

Use it to test everything after the cameras, one piece at a time:
  the ROS side alone:          ros2 run hand_teleop fake_hand           (sends to 127.0.0.1:5005)
  the network to the ROS box:  on Windows:  python fake_hand.py --udp <ROS computer IP>:5005
It needs only plain Python (no ROS, no numpy), so this same file runs on Windows and on Linux.

What it sends, over and over:
  1 s    "hold still"   - the baseline is being set (robot side: not engaged)
  16 s   hand moving    - two 5 cm circles (one every 8 s), 2 cm up and down, turning +/-20 deg,
                           grip opening and closing
  1 s    hand lost      - the robot side should disengage, then engage again when the hand is back
"""
import argparse
import json
import math
import socket
import time

HOME = (0.0, 0.0, 0.25)                                  # hand position at the baseline, rig frame, metres
Q_HOME = (-math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))    # hand pointing away from you (its z along rig +y)
HOLD_S, LOST_S = 1.0, 1.0
LAPS = 2             # circles per cycle: always whole circles, so the hand is back at the start when lost
LAP_S = 8.0          # one circle every 8 s (--lap to change); faster asks more of the arm than it can do
TURN_DEG = 20.0      # turning back and forth by this much (--turn)


def qmul(a, b):
    """Quaternion product a*b, both (x, y, z, w)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def message(t):
    """A message with the same fields hand_pose.py sends, for `t` seconds after starting."""
    now = time.monotonic()
    if t < HOLD_S:
        return dict(t=now, valid=True, baseline_set=False, holding=True, hold_progress=t / HOLD_S,
                    abs_pos=list(HOME), abs_quat=list(Q_HOME), aperture=0.045), "holding still for baseline"
    move_s = LAPS * LAP_S
    c = (t - HOLD_S) % (move_s + LOST_S)
    if c >= move_s:
        return dict(t=now, valid=False, baseline_set=True, holding=False, hold_progress=0.0), "hand lost"
    w = 2 * math.pi * c / LAP_S                              # angle around the circle
    pos = (0.05 * math.sin(w), 0.05 * (1 - math.cos(w)), 0.02 * math.sin(w / 2))
    yaw = math.radians(TURN_DEG) * math.sin(w)               # turning about rig z (up)
    q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))     # rotation since the baseline
    aperture = 0.045 + 0.03 * math.sin(w * 1.5)
    msg = dict(t=now, valid=True, baseline_set=True, holding=False, hold_progress=0.0,
               abs_pos=[h + p for h, p in zip(HOME, pos)], abs_quat=list(qmul(q, Q_HOME)), aperture=aperture,
               pos=list(pos), quat=list(q), rot_deg=[0.0, 0.0, math.degrees(yaw)])
    status = (f"moving: x {pos[0] * 1000:+5.0f}  y {pos[1] * 1000:+5.0f}  z {pos[2] * 1000:+5.0f} mm   "
              f"turn {math.degrees(yaw):+5.1f} deg   grip {aperture * 1000:3.0f} mm")
    return msg, status


def main(argv=None):
    ap = argparse.ArgumentParser(description="Send made-up hand poses, like hand_pose.py does.")
    ap.add_argument("--udp", default="127.0.0.1:5005", help="where to send (host:port)")
    ap.add_argument("--rate", type=float, default=60.0, help="messages per second")
    ap.add_argument("--lap", type=float, default=LAP_S, help="seconds per circle (smaller = faster)")
    ap.add_argument("--turn", type=float, default=TURN_DEG, help="how far the hand turns back and forth, degrees")
    args, _ = ap.parse_known_args(argv)                      # ignores any --ros-args
    globals().update(LAP_S=args.lap, TURN_DEG=args.turn)
    host, port = args.udp.rsplit(":", 1)
    dest = (host, int(port))
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    print(f"Sending fake hand poses to {dest[0]}:{dest[1]} at {args.rate:.0f}/s. Ctrl+C to stop.")
    start = time.monotonic()
    next_print = 0.0
    try:
        while True:
            t = time.monotonic() - start
            msg, status = message(t)
            sock.sendto(json.dumps(msg).encode(), dest)
            if t >= next_print:
                print(f"{t:6.1f} s  {status}")
                next_print += 1.0
            time.sleep(1.0 / args.rate)
    except KeyboardInterrupt:
        print("stopped")


if __name__ == "__main__":
    main()
