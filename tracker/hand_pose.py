#!/usr/bin/env python3
"""
hand_pose.py - live 3D hand position and orientation from the two calibrated cameras.

Run it (after calibrate.py has made calibration.json):
    python hand_pose.py

1. Put your hand in the workspace in your "home" pose and HOLD IT STILL for one second.
   That pose becomes the baseline (zero). Press B any time to set a new baseline.
2. From then on it reports how far your hand has moved and turned since the baseline:
     position   - the pinch point (midway between thumb tip and index tip), in metres
     quaternion - the hand's rotation since the baseline, (x, y, z, w) like ROS uses
     aperture   - thumb-tip to index-tip distance, in metres (for the gripper)
   Directions are the rig's: x to your right, y away from you, z up.
3. Every update is also sent as a small JSON message over UDP (default 127.0.0.1:5005),
   which the robot side (a ROS node later) can listen to. Try:  python listen_udp.py

Orientation: axes match the Kinova Gen3 Lite tool_frame (z out of the gripper, x = jaw direction):
  z = wrist -> pinch point,  x = thumb tip -> index tip (perpendicular to z),  y = z cross x.
When the tips are closer than 25 mm the jaw direction is just noise, so it rides on the palm
(knuckles) instead, keeping the last offset so nothing jumps.
Press F (or use --frame palm) to use the palm frame all the time.

Speed: the hand is searched for in both camera pictures at the same time (one thread per camera),
and the window is drawn separately, so it never slows the tracking down.
Add --sequential to search one picture after the other instead, to compare the speed.

Keys: B = new baseline (hold still for 1 s)   F = switch orientation method   Q = quit
"""
import argparse
import csv
import json
import queue
import socket
import sys
import threading
import time
import traceback
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np

FOLDER = Path(__file__).resolve().parent
WRIST, THUMB_TIP, INDEX_MCP, INDEX_TIP, MIDDLE_MCP, PINKY_MCP = 0, 4, 5, 8, 9, 17
KEY_POINTS = [WRIST, THUMB_TIP, INDEX_MCP, INDEX_TIP, MIDDLE_MCP, PINKY_MCP]
MAX_REPROJ_PX = 15.0          # default for --max-error: a point whose two views disagree by more is rejected
POINT_NAMES = {0: "wrist", 4: "thumb tip", 5: "index knuckle", 8: "index tip", 9: "middle knuckle", 17: "pinky knuckle"}
MAX_SYNC_S = 0.040            # pictures from the two cameras must be this close in time
HOLD_S, HOLD_MM, HOLD_DEG = 1.0, 6.0, 4.0   # baseline: 1 s with < 6 mm and < 4 deg of movement


# ----------------------------------------------------------------------------
# Small maths helpers (numpy only)
# ----------------------------------------------------------------------------
def unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-9 else v


def mat_to_quat(R):
    """Rotation matrix -> quaternion (x, y, z, w)."""
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    q /= np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def rotvec_deg(R):
    """Rotation as axis * angle (degrees): how much it turned about x, y and z."""
    rv, _ = cv2.Rodrigues(R)
    return np.degrees(rv.ravel())


def angle_deg(Ra, Rb):
    c = (np.trace(Ra @ Rb.T) - 1) / 2
    return float(np.degrees(np.arccos(np.clip(c, -1, 1))))


def mean_rotation(Rs):
    U, _, Vt = np.linalg.svd(np.sum(Rs, axis=0))
    return U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt


class OneEuro:
    """One Euro filter: smooths jitter when still, follows quickly when moving."""

    def __init__(self, min_cutoff=1.5, beta=0.01, d_cutoff=1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.x = self.dx = self.t = None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2 * np.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def reset(self):
        self.x = self.dx = self.t = None

    def __call__(self, t, x):
        if self.t is None or t <= self.t:
            self.x, self.dx, self.t = x.copy(), np.zeros_like(x), t
            return x
        dt = t - self.t
        dx = (x - self.x) / dt
        a_d = self._alpha(self.d_cutoff, dt)
        self.dx = a_d * dx + (1 - a_d) * self.dx
        speed = np.linalg.norm(self.dx, axis=-1, keepdims=True)
        a = self._alpha(self.min_cutoff + self.beta * speed, dt)
        self.x = a * x + (1 - a) * self.x
        self.t = t
        return self.x


# ----------------------------------------------------------------------------
# Calibration and triangulation
# ----------------------------------------------------------------------------
class Calibration:
    def __init__(self, path):
        d = json.loads(Path(path).read_text())
        self.data = d
        self.size = tuple(d["image_size"])
        self.cams = []
        for name in ("TOP", "SIDE"):
            c = d[name]
            K, D = np.array(c["K"]), np.array(c["D"])
            R, t = np.array(c["R"]), np.array(c["t"]).reshape(3, 1)
            self.cams.append(dict(name=name, source=c["source"], K=K, D=D, R=R, t=t, P=K @ np.hstack([R, t]),
                                  size=tuple(c.get("image_size", d["image_size"]))))   # older files: one size

    def triangulate(self, uv_top, uv_side):
        """uv_*: Nx2 pixel coordinates. Returns Nx3 points (mm, rig frame) and Nx1 reprojection error (px)."""
        und = []
        for cam, uv in zip(self.cams, (uv_top, uv_side)):
            und.append(cv2.undistortPoints(uv.reshape(-1, 1, 2).astype(np.float64), cam["K"], cam["D"],
                                           P=cam["K"]).reshape(-1, 2))
        X = cv2.triangulatePoints(self.cams[0]["P"], self.cams[1]["P"], und[0].T, und[1].T)
        X = (X[:3] / X[3]).T
        err = np.zeros(len(X))
        Xh = np.hstack([X, np.ones((len(X), 1))])
        for cam, u in zip(self.cams, und):
            p = (cam["P"] @ Xh.T).T
            err = np.maximum(err, np.linalg.norm(p[:, :2] / p[:, 2:3] - u, axis=1))
        return X, err


# ----------------------------------------------------------------------------
# Hand frame and the baseline / relative-pose logic
# ----------------------------------------------------------------------------
# Hand frames use the Kinova Gen3 Lite tool_frame convention:
#   z = out of the "gripper" (approach), x = the direction the jaws close along, y = z cross x.
def palm_frame(P):
    """From points that don't move when you pinch: z = wrist -> middle knuckle,
    x = pinky knuckle -> index knuckle (across the hand), made perpendicular to z."""
    z = unit(P[MIDDLE_MCP] - P[WRIST])
    a = P[INDEX_MCP] - P[PINKY_MCP]
    x = unit(a - np.dot(a, z) * z)
    return np.column_stack([x, np.cross(z, x), z])


def pinch_frame(P):
    """Thumb tip / index tip / wrist: z = wrist -> pinch point (approach, out of the 'gripper'),
    x = thumb tip -> index tip (jaw closing direction), made perpendicular to z, y = z cross x."""
    z = unit((P[THUMB_TIP] + P[INDEX_TIP]) / 2 - P[WRIST])
    j = P[INDEX_TIP] - P[THUMB_TIP]
    x = unit(j - np.dot(j, z) * z)
    return np.column_stack([x, np.cross(z, x), z])


class PoseTracker:
    def __init__(self, frame_mode="pinch"):
        self.mode = frame_mode
        self.filter = OneEuro()
        self.base = None                       # (p0, R0)
        self.want_baseline = True
        self.hold = deque()
        self.hold_start = None
        self.offset = np.eye(3)                # pinch mode: palm -> pinch frame, kept for when tips touch
        self.pinch_ok = True
        self.last = None

    def request_baseline(self):
        """Forget the old zero; nothing relative is reported until the new 1-second hold completes,
        so the robot side sees no motion while you re-zero (this is also how a clutch would work)."""
        self.base = None
        self.want_baseline = True
        self.hold.clear()
        self.hold_start = None

    def _orientation(self, P, aperture):
        Rp = palm_frame(P)
        if self.mode == "palm":
            return Rp
        # tips closer than 25 mm: the thumb->index direction is just noise, so ride on the palm frame
        if self.pinch_ok and aperture < 25:
            self.pinch_ok = False
        elif not self.pinch_ok and aperture > 30:
            self.pinch_ok = True
        if self.pinch_ok:
            Rq = pinch_frame(P)
            self.offset = Rp.T @ Rq
            return Rq
        return Rp @ self.offset

    def update(self, t, points):
        """points: dict {landmark index: xyz mm} for KEY_POINTS, or None if the hand isn't tracked."""
        out = {"t": t, "valid": False, "baseline_set": self.base is not None,
               "holding": self.want_baseline, "hold_progress": 0.0}
        if points is None:
            self.filter.reset()
            self.hold.clear()
            self.hold_start = None
            return out
        arr = self.filter(t, np.array([points[i] for i in KEY_POINTS]))
        P = dict(zip(KEY_POINTS, arr))
        p = (P[THUMB_TIP] + P[INDEX_TIP]) / 2
        aperture = float(np.linalg.norm(P[INDEX_TIP] - P[THUMB_TIP]))
        R = self._orientation(P, aperture)

        if self.want_baseline:
            if self.hold:
                ps = np.array([h[0] for h in self.hold])
                Rm = mean_rotation([h[1] for h in self.hold])
                if np.linalg.norm(p - ps.mean(axis=0)) > HOLD_MM or angle_deg(R, Rm) > HOLD_DEG:
                    self.hold.clear()                       # moved: start the 1-second count again
            if not self.hold:
                self.hold_start = t
            self.hold.append((p, R))
            out["hold_progress"] = min(1.0, (t - self.hold_start) / HOLD_S)
            if t - self.hold_start >= HOLD_S and len(self.hold) >= 8:
                self.base = (np.mean([h[0] for h in self.hold], axis=0), mean_rotation([h[1] for h in self.hold]))
                self.want_baseline = False
                self.hold.clear()
                out["baseline_set"], out["holding"] = True, False

        out.update(valid=True, abs_pos=(p / 1000).tolist(), abs_quat=mat_to_quat(R).tolist(),
                   aperture=aperture / 1000)
        if self.base is not None:
            p0, R0 = self.base
            Rd = R @ R0.T                                   # rotation since the baseline, rig frame
            out.update(pos=((p - p0) / 1000).tolist(), quat=mat_to_quat(Rd).tolist(),
                       rot_deg=rotvec_deg(Rd).tolist())
        self.last = out
        return out


# ----------------------------------------------------------------------------
# Live program
# ----------------------------------------------------------------------------
class HandPipeline:
    """Does all the tracking on a background thread, so the window can never slow it down:

        newest picture from each camera
          -> look for the hand in BOTH pictures at the same time (one worker thread per camera)
          -> triangulate -> update the pose -> send it over UDP (and to the log file)

    MediaPipe does its heavy work in C++, which lets Python threads truly run side by side,
    so searching both pictures takes about as long as searching one.
    The window (main thread) only draws `self.view`, the newest results."""

    def __init__(self, readers, landmarkers, calib, tracker, sock=None, dest=None, log=None, parallel=True,
                 max_error=MAX_REPROJ_PX):
        import mediapipe as mp
        self.max_error = max_error
        self.mp = mp
        self.readers, self.landmarkers, self.calib, self.tracker = readers, landmarkers, calib, tracker
        self.sock, self.dest, self.log = sock, dest, log
        self.parallel = parallel
        self.pool = ThreadPoolExecutor(max_workers=len(readers), thread_name_prefix="find_hand") if parallel else None
        self.commands = queue.SimpleQueue()          # key presses from the window: "baseline" or "switch"
        self.view = None                             # newest results for the screen (replaced, never edited)
        self.error = None
        self.running = True
        self.thread = threading.Thread(target=self._run, name="hand_pipeline", daemon=True)
        self.thread.start()

    def send(self, command):
        self.commands.put(command)

    def stop(self):
        self.running = False
        self.thread.join(timeout=3)
        if self.pool:
            self.pool.shutdown(wait=True)

    def _find_hand(self, i, frame, ts):
        """Look for the hand in camera i's picture. Returns (21x2 pixel points, landmarks) or (None, None)."""
        mp = self.mp
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        res = self.landmarkers[i].detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), ts)
        if not res.hand_landmarks:
            return None, None
        h, w = frame.shape[:2]
        hand = res.hand_landmarks[0]
        return np.array([[lm.x * w, lm.y * h] for lm in hand]), hand

    def _run(self):
        try:
            self._loop()
        except Exception as err:                     # the window shows this and closes
            self.error = err
            traceback.print_exc()

    def _loop(self):
        n = len(self.readers)
        last_id, last_ts = [0] * n, [0] * n
        rate_t = deque(maxlen=30)
        while self.running:
            while not self.commands.empty():         # B or F pressed in the window
                if self.commands.get() == "switch":
                    self.tracker.mode = "pinch" if self.tracker.mode == "palm" else "palm"
                self.tracker.request_baseline()      # both need a new zero

            # Wait until every camera has a picture we haven't used yet, then take the newest from
            # each at the same moment, so the two pictures are as close together in time as possible.
            for i, r in enumerate(self.readers):
                r.wait_newer(last_id[i], timeout=0.1)
            grabbed = [r.latest() for r in self.readers]          # (frame, id, time) per camera
            if any(f is None or fid == last_id[i] for i, (f, fid, _) in enumerate(grabbed)):
                continue
            for i, (_, fid, ft) in enumerate(grabbed):
                last_id[i] = fid
                last_ts[i] = max(last_ts[i] + 1, int(ft * 1000))  # MediaPipe needs increasing times

            # Look for the hand in both pictures: at the same time, or one after the other.
            t0 = time.perf_counter()
            if self.pool:
                jobs = [self.pool.submit(self._find_hand, i, g[0], last_ts[i]) for i, g in enumerate(grabbed)]
                found = [job.result() for job in jobs]
            else:
                found = [self._find_hand(i, g[0], last_ts[i]) for i, g in enumerate(grabbed)]
            search_ms = (time.perf_counter() - t0) * 1000

            (a, _), (b, _) = found
            t1, t2 = grabbed[0][2], grabbed[1][2]
            t, skew = max(t1, t2), abs(t1 - t2)
            err, worst, points = None, None, None
            if a is not None and b is not None and skew < MAX_SYNC_S:
                X, e = self.calib.triangulate(a, b)
                worst = max(KEY_POINTS, key=lambda k: e[k])
                err = float(e[worst])
                if err < self.max_error:
                    points = {k: X[k] for k in KEY_POINTS}
            out = self.tracker.update(t, points)
            if self.sock:
                self.sock.sendto(json.dumps(out).encode(), self.dest)
            if self.log and out["valid"] and "pos" in out:
                self.log.writerow([f"{t:.4f}", 1, *[f"{v:.5f}" for v in out["pos"]],
                                   *[f"{v:.5f}" for v in out["quat"]], f"{out['aperture']:.4f}"])
            rate_t.append(time.monotonic())
            rate = (len(rate_t) - 1) / (rate_t[-1] - rate_t[0]) if len(rate_t) > 2 else 0.0
            self.view = dict(frames=[g[0] for g in grabbed], hands=[h for _, h in found], out=out, err=err,
                             worst=POINT_NAMES.get(worst, ""), max_error=self.max_error,
                             skew=skew, search_ms=search_ms, rate=rate, mode=self.tracker.mode)


def draw_screen(view, parallel, draw_hand, text):
    """The window: both camera pictures with the hand drawn on, and the numbers underneath."""
    panels = []
    for i, name in enumerate(("TOP", "SIDE")):
        if view is None:
            img = np.zeros((400, 640, 3), np.uint8)
        else:
            img = cv2.resize(view["frames"][i], (640, 400))
            if view["hands"][i] is not None:
                draw_hand(img, view["hands"][i])
        text(img, name, (12, 34), (255, 255, 255), 1.0, 2)
        panels.append(img)
    screen = np.hstack(panels)
    panel = np.full((190, screen.shape[1], 3), 28, np.uint8)
    out = view["out"] if view else {"valid": False}
    if view is None:
        status, col = "WAITING FOR BOTH CAMERAS ...", (200, 200, 200)
    elif not out["valid"]:
        status, col = "HAND NOT SEEN CLEARLY BY BOTH CAMERAS", (70, 70, 235)
    elif out["holding"]:
        status, col = f"HOLD YOUR HAND STILL ...  {int(out['hold_progress'] * 100)}%", (0, 210, 240)
    else:
        status, col = "TRACKING  (B = new baseline)", (80, 200, 80)
    cv2.putText(panel, status, (15, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.95, col, 2, cv2.LINE_AA)
    lines = []
    if out["valid"] and "pos" in out:
        d = np.array(out["pos"]) * 1000
        rv = out["rot_deg"]
        q = out["quat"]
        lines += [f"Moved since baseline:   x {d[0]:+7.1f}   y {d[1]:+7.1f}   z {d[2]:+7.1f}  mm"
                  "     (x right, y away, z up)",
                  f"Turned since baseline:  about x {rv[0]:+6.1f}   about y {rv[1]:+6.1f}   "
                  f"about z {rv[2]:+6.1f}  deg",
                  f"Quaternion (x, y, z, w): {q[0]:+.3f} {q[1]:+.3f} {q[2]:+.3f} {q[3]:+.3f}"
                  f"        Grip opening: {out['aperture'] * 1000:5.1f} mm"]
    if view is not None:
        q_txt = (f"{view['err']:.1f} px ({view['worst']}; limit {view['max_error']:.0f})"
                 if view["err"] is not None else "--")
        lines.append(f"Worst point mismatch {q_txt}    camera time gap {view['skew'] * 1000:.0f} ms")
        how = "both cameras at once" if parallel else "one camera after the other"
        lines.append(f"Updates {view['rate']:4.0f}/s    hand search {view['search_ms']:4.1f} ms per pair ({how})"
                     f"    orientation: {view['mode']} (F to switch)")
    for k, s in enumerate(lines):
        cv2.putText(panel, s, (15, 75 + 22 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (235, 235, 235), 1, cv2.LINE_AA)
    return np.vstack([screen, panel])


def run(args):
    from desk_test import CameraReader, get_model, make_landmarker, draw_hand, text

    calib = Calibration(args.calib)
    sources = [args.top if args.top is not None else calib.cams[0]["source"],
               args.side if args.side is not None else calib.cams[1]["source"]]
    readers = [CameraReader(n, s) for n, s in zip(("TOP", "SIDE"), sources)]
    for r, cam in zip(readers, calib.cams):
        if (r.width, r.height) != cam["size"]:
            print(f"WARNING: the {r.name} camera gives {r.width}x{r.height} pictures but was calibrated at "
                  f"{cam['size'][0]}x{cam['size'][1]}. Tracking will be wrong: recalibrate, or check the camera numbers.")
    model = get_model()
    landmarkers = [make_landmarker(model) for _ in readers]      # one hand finder per camera
    tracker = PoseTracker(args.frame)
    sock, dest = None, None
    if not args.no_udp:
        host, port = args.udp.rsplit(":", 1)
        sock, dest = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), (host, int(port))
    log_file = log = None
    if args.log:
        log_file = open(args.log, "w", newline="")
        log = csv.writer(log_file)
        log.writerow(["t", "valid", "dx_m", "dy_m", "dz_m", "qx", "qy", "qz", "qw", "aperture_m"])

    parallel = not args.sequential
    print(f"Running. Orientation method: {args.frame}. Hand search: "
          + ("both cameras at once" if parallel else "one camera after the other") + ". "
          + (f"Sending UDP to {dest[0]}:{dest[1]}" if sock else "UDP off"))
    pipe = None
    try:
        pipe = HandPipeline(readers, landmarkers, calib, tracker, sock, dest, log, parallel, args.max_error)
        cv2.namedWindow("hand pose", cv2.WINDOW_NORMAL)
        cv2.imshow("hand pose", draw_screen(None, parallel, draw_hand, text))
        shown, last_draw = None, 0.0
        while True:
            if pipe.error is not None:
                print(f"Tracking stopped because of an error: {pipe.error}")
                break
            view = pipe.view
            if view is not shown and time.monotonic() - last_draw >= 1 / 30:   # redraw at most 30 times/s
                shown, last_draw = view, time.monotonic()
                cv2.imshow("hand pose", draw_screen(view, parallel, draw_hand, text))
            key = cv2.waitKey(5) & 0xFF
            try:
                if cv2.getWindowProperty("hand pose", cv2.WND_PROP_VISIBLE) < 1:
                    break
            except cv2.error:
                break
            if key in (ord("q"), ord("Q"), 27):
                break
            if key in (ord("b"), ord("B")):
                pipe.send("baseline")
            if key in (ord("f"), ord("F")):
                pipe.send("switch")                  # a new method also needs a new zero
    finally:
        if pipe:
            pipe.stop()
        for r in readers:
            r.stop()
        for lm in landmarkers:
            lm.close()
        if log_file:
            log_file.close()
        cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser(description="Live 3D hand pose relative to a baseline.")
    ap.add_argument("--calib", default=str(FOLDER / "calibration.json"))
    ap.add_argument("--frame", choices=["pinch", "palm"], default="pinch",
                    help="orientation from thumb tip, index tip and wrist (default), or from the palm knuckles")
    ap.add_argument("--udp", default="127.0.0.1:5005", help="where to send pose messages (host:port)")
    ap.add_argument("--no-udp", action="store_true")
    ap.add_argument("--log", help="also save poses to this CSV file")
    ap.add_argument("--top", type=int, help="override the TOP camera number")
    ap.add_argument("--side", type=int, help="override the SIDE camera number")
    ap.add_argument("--max-error", type=float, default=MAX_REPROJ_PX,
                    help="largest allowed disagreement between the two cameras, in pixels (default 15)")
    ap.add_argument("--sequential", action="store_true",
                    help="search the two pictures one after the other instead of at the same time (to compare)")
    args = ap.parse_args()
    if not Path(args.calib).exists():
        print(f"No calibration found at {args.calib}. Run calibrate.py first.")
        sys.exit(1)
    run(args)


if __name__ == "__main__":
    main()
