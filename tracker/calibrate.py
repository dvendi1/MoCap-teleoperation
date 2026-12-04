#!/usr/bin/env python3
"""
calibrate.py - one-time calibration of the TOP and SIDE cameras with a printed ChArUco board.

  1. python calibrate.py board
        Makes charuco_board.pdf. Print it at 100% ("Actual size"), tape it flat to stiff
        cardboard, and measure one black square with a ruler (it should be 30.0 mm).

  2. python calibrate.py run 1 2 --square 30.0
        (first number = TOP camera, second = SIDE camera, same as desk_test.py)
        - Slowly move the board around in front of the cameras. Good views are saved automatically.
        - When all three counters turn green, press C to calculate.
        - Lay the board FLAT on the desk under the middle of the hand workspace, printed side up,
          top edge of the page pointing AWAY from you. Press O. This sets the origin.
        - The result is saved to calibration.json.

Coordinates in calibration.json (mm): X to your right, Y away from you, Z up,
origin on the desk at the centre of the board when you pressed O.
"""
import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

FOLDER = Path(__file__).resolve().parent
CALIB_FILE = FOLDER / "calibration.json"
COLS, ROWS = 7, 5                         # squares across / down
SQUARE_MM, MARKER_RATIO = 30.0, 22.0 / 30.0
DICT = cv2.aruco.DICT_5X5_100
MIN_CORNERS = 8                           # a camera "sees" the board if it finds at least this many corners
TARGET_EACH, TARGET_BOTH = 20, 12         # views needed before calculating
NAMES = ["TOP", "SIDE"]


def make_board(square_mm=SQUARE_MM):
    d = cv2.aruco.getPredefinedDictionary(DICT)
    return cv2.aruco.CharucoBoard((COLS, ROWS), square_mm, square_mm * MARKER_RATIO, d)


# ----------------------------------------------------------------------------
# Step 1: the printable board
# ----------------------------------------------------------------------------
def write_board_pdf(path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    board = make_board()
    img = board.generateImage((COLS * 300, ROWS * 300), marginSize=0)
    W, H = 11.0, 8.5                                   # US Letter, landscape (also fits on A4)
    bw, bh = COLS * SQUARE_MM / 25.4, ROWS * SQUARE_MM / 25.4
    fig = plt.figure(figsize=(W, H))
    ax = fig.add_axes([(W - bw) / 2 / W, (H - bh) / 2 / H + 0.03, bw / W, bh / H])
    ax.imshow(img, cmap="gray", interpolation="nearest", vmin=0, vmax=255)
    ax.axis("off")
    fig.text(0.5, 0.93, "TOP EDGE  -  point this edge AWAY from you when the board lies on the desk",
             ha="center", fontsize=12, weight="bold")
    fig.text(0.5, 0.08, f"Print at 100% / 'Actual size'. Each square must measure {SQUARE_MM:.1f} mm. "
             "Measure one with a ruler and give that number to calibrate.py with --square.",
             ha="center", fontsize=10)
    # 100 mm check line
    x0 = (W - 100 / 25.4) / 2 / W
    fig.add_artist(plt.Line2D([x0, x0 + 100 / 25.4 / W], [0.05, 0.05], color="black", lw=1.5))
    fig.text(0.5, 0.025, "this line should be exactly 100 mm long", ha="center", fontsize=9)
    fig.savefig(path)
    print(f"Saved {path}. Print it at 100% scale (\"Actual size\", not \"Fit to page\").")


# ----------------------------------------------------------------------------
# Board detection and the calibration maths (no camera code here, so it can be tested)
# ----------------------------------------------------------------------------
class BoardFinder:
    def __init__(self, square_mm):
        self.board = make_board(square_mm)
        self.detector = cv2.aruco.CharucoDetector(self.board)
        self.square = square_mm
        self.centre = np.array([COLS * square_mm / 2, ROWS * square_mm / 2, 0.0])

    def find(self, frame):
        """Returns (corners Nx2 float32, ids N int) or (None, None)."""
        gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        cc, ci, _, _ = self.detector.detectBoard(gray)
        if cc is None or ci is None or len(cc) < 4:
            return None, None
        return cc.reshape(-1, 2).astype(np.float32), ci.ravel().astype(int)

    def object_points(self, ids):
        return self.board.getChessboardCorners()[ids].astype(np.float32)


def calibrate_intrinsics(finder, views, image_size):
    """views: list of (corners, ids). Returns K, D, rms."""
    obj = [finder.object_points(ids) for c, ids in views]
    img = [c for c, ids in views]
    rms, K, D, _, _ = cv2.calibrateCamera(obj, img, image_size, None, None)
    return K, D, rms


def calibrate_stereo(finder, pairs, K1, D1, K2, D2, image_size):
    """pairs: list of ((c1, ids1), (c2, ids2)). Uses only corners both cameras saw.
    Returns R, T (x_cam2 = R x_cam1 + T) and rms."""
    obj, im1, im2 = [], [], []
    for (c1, i1), (c2, i2) in pairs:
        common = np.intersect1d(i1, i2)
        if len(common) < 6:
            continue
        s1 = {k: n for n, k in enumerate(i1)}
        s2 = {k: n for n, k in enumerate(i2)}
        obj.append(finder.object_points(common))
        im1.append(np.array([c1[s1[k]] for k in common], np.float32))
        im2.append(np.array([c2[s2[k]] for k in common], np.float32))
    if len(obj) < 5:
        raise RuntimeError(f"Only {len(obj)} views where both cameras saw enough of the same corners (need 5+).")
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-7)
    rms, _, _, _, _, R, T, _, _ = cv2.stereoCalibrate(obj, im1, im2, K1, D1, K2, D2, image_size,
                                                      flags=cv2.CALIB_FIX_INTRINSIC, criteria=crit)
    return R, T.reshape(3), rms, len(obj)


# board (x right, y down the page, z into the paper) -> rig world (x right, y away, z up)
R_WB = np.diag([1.0, -1.0, -1.0])


def world_from_origin_view(finder, view, K, D, which, R12, T12):
    """Board lying flat at the origin, seen by camera `which` (0 = TOP, 1 = SIDE).
    Returns world->camera (R, t) for both cameras, plus the PnP reprojection error."""
    corners, ids = view
    obj = finder.object_points(ids)
    ok, rvec, tvec = cv2.solvePnP(obj, corners, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError("Could not work out where the board is.")
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - corners) ** 2, axis=1))))
    Rb, _ = cv2.Rodrigues(rvec)
    tb = tvec.reshape(3)
    # p_board = R_WB p_world + centre   ->   p_cam = Rb R_WB p_world + (Rb centre + tb)
    Rw = Rb @ R_WB
    tw = Rb @ finder.centre + tb
    if which == 0:
        R1, t1 = Rw, tw
        R2, t2 = R12 @ R1, R12 @ t1 + T12
    else:
        R2, t2 = Rw, tw
        R1, t1 = R12.T @ R2, R12.T @ (t2 - T12)
    return (R1, t1), (R2, t2), err


def camera_position(R, t):
    return -R.T @ t


# ----------------------------------------------------------------------------
# Step 2: live capture and calculation
# ----------------------------------------------------------------------------
def run(sources, square_mm):
    from desk_test import CameraReader, text                     # reuse the camera code
    finder = BoardFinder(square_mm)
    readers = []
    for name, src in zip(NAMES, sources):
        print(f"Opening {name} camera ({src})...")
        readers.append(CameraReader(name, src))
    sizes = [(r.width, r.height) for r in readers]     # each camera's own picture size (they can differ)
    size = sizes[0]
    views = [[], []]                  # per-camera views
    pairs = []                        # views where both saw the board
    prev = [None, None]               # previous frame's detection, for the "is it steady" test
    last_saved = [None, None]
    last_time = 0.0
    result = None                     # (K1, D1, K2, D2, R, T, report)
    stage = "collect"                 # collect -> origin -> done
    message = "Move the board slowly in front of the cameras"
    cv2.namedWindow("calibrate", cv2.WINDOW_NORMAL)

    def moved_enough(det, last):
        if last is None:
            return True
        common, a, b = np.intersect1d(det[1], last[1], return_indices=True)
        if len(common) < 4:
            return True
        return float(np.mean(np.linalg.norm(det[0][a] - last[0][b], axis=1))) > 60.0

    try:
        while True:
            frames = [r.latest()[0] for r in readers]
            if any(f is None for f in frames):
                cv2.waitKey(10)
                continue
            dets = [finder.find(f) for f in frames]
            seen = [d[0] is not None and len(d[0]) >= MIN_CORNERS for d in dets]
            steady = []
            for i in range(2):
                if not seen[i] or prev[i] is None or prev[i][0] is None:
                    steady.append(False)
                    continue
                common, a, b = np.intersect1d(dets[i][1], prev[i][1], return_indices=True)
                steady.append(len(common) >= 4 and
                              float(np.mean(np.linalg.norm(dets[i][0][a] - prev[i][0][b], axis=1))) < 1.5)
            prev = dets
            now = time.monotonic()
            if stage == "collect" and any(seen) and all(st or not s for st, s in zip(steady, seen)) \
                    and now - last_time > 0.7:
                new = [seen[i] and moved_enough(dets[i], last_saved[i]) for i in range(2)]
                if any(new):
                    for i in range(2):
                        if seen[i]:
                            views[i].append(dets[i])
                            last_saved[i] = dets[i]
                    if all(seen):
                        pairs.append((dets[0], dets[1]))
                    last_time = now

            # ---- draw ----
            panels = []
            for i, (f, (c, ids)) in enumerate(zip(frames, dets)):
                img = f.copy()
                if c is not None:
                    for p in c:
                        cv2.circle(img, (int(p[0]), int(p[1])), 5, (0, 255, 0) if seen[i] else (0, 200, 255), -1)
                img = cv2.resize(img, (640, 400))
                text(img, NAMES[i], (10, 30), (255, 255, 255), 0.9, 2)
                n = 0 if c is None else len(c)
                text(img, f"corners found: {n}", (10, 60), (0, 255, 0) if seen[i] else (0, 200, 255), 0.6, 1)
                panels.append(img)
            screen = np.hstack(panels)
            bar = np.full((130, screen.shape[1], 3), 25, np.uint8)
            cnt = [(f"TOP views {len(views[0])}/{TARGET_EACH}", len(views[0]) >= TARGET_EACH),
                   (f"SIDE views {len(views[1])}/{TARGET_EACH}", len(views[1]) >= TARGET_EACH),
                   (f"BOTH at once {len(pairs)}/{TARGET_BOTH}", len(pairs) >= TARGET_BOTH)]
            for k, (s, ok) in enumerate(cnt):
                cv2.putText(bar, s, (15 + 300 * k, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65,
                            (80, 220, 80) if ok else (0, 200, 240), 2, cv2.LINE_AA)
            if stage == "collect":
                ready = all(ok for _, ok in cnt)
                hint = ("Ready - press C to calculate" if ready else
                        "Tilt the board, move it near and far, into the corners. For BOTH: face it between the cameras.")
            elif stage == "origin":
                hint = "Lay the board FLAT on the desk, top edge away from you, under the workspace. Press O."
            else:
                hint = "Saved calibration.json - press Q to finish"
            cv2.putText(bar, hint, (15, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (235, 235, 235), 1, cv2.LINE_AA)
            cv2.putText(bar, message, (15, 105), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 220, 255), 1, cv2.LINE_AA)
            cv2.imshow("calibrate", np.vstack([screen, bar]))

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), ord("Q"), 27):
                break
            if key in (ord("c"), ord("C")) and stage == "collect":
                try:
                    message = "Calculating... (this can take a few seconds)"
                    print(message)
                    K1, D1, rms1 = calibrate_intrinsics(finder, views[0], sizes[0])
                    K2, D2, rms2 = calibrate_intrinsics(finder, views[1], sizes[1])
                    R, T, rms_s, n_used = calibrate_stereo(finder, pairs, K1, D1, K2, D2, size)
                    result = (K1, D1, K2, D2, R, T, dict(rms_top=rms1, rms_side=rms2, rms_stereo=rms_s,
                                                         views_top=len(views[0]), views_side=len(views[1]),
                                                         views_both=n_used))
                    message = (f"Lens fit error: TOP {rms1:.2f} px, SIDE {rms2:.2f} px, "
                               f"between cameras {rms_s:.2f} px  (under 1 px is good)")
                    print(message)
                    print(f"Distance between the cameras: {np.linalg.norm(T):.0f} mm")
                    stage = "origin"
                except Exception as err:
                    message = f"Calculation failed: {err}  - collect more views and try again"
                    print(message)
            if key in (ord("o"), ord("O")) and stage == "origin":
                K1, D1, K2, D2, R, T, report = result
                cand = [i for i in range(2) if dets[i][0] is not None and len(dets[i][0]) >= 12]
                if not cand:
                    message = "Neither camera sees enough of the flat board - move it or add light"
                    continue
                i = 0 if 0 in cand else cand[0]
                (R1, t1), (R2, t2), err = world_from_origin_view(finder, dets[i], (K1, K2)[i], (D1, D2)[i], i, R, T)
                save(sources, sizes, square_mm, K1, D1, K2, D2, R1, t1, R2, t2, report, err)
                p1, p2 = camera_position(R1, t1), camera_position(R2, t2)
                message = (f"Saved. TOP camera at x {p1[0]:.0f} y {p1[1]:.0f} z {p1[2]:.0f} mm,  "
                           f"SIDE at x {p2[0]:.0f} y {p2[1]:.0f} z {p2[2]:.0f} mm")
                print(message)
                print("Check these against a tape measure from the board centre (x right, y away, z up).")
                stage = "done"
    finally:
        for r in readers:
            r.stop()
        cv2.destroyAllWindows()


def save(sources, sizes, square_mm, K1, D1, K2, D2, R1, t1, R2, t2, report, origin_err):
    def cam(src, size, K, D, R, t, rms):
        return {"source": src, "image_size": list(size), "K": K.tolist(), "D": D.ravel().tolist(),
                "R": R.tolist(), "t": t.tolist(), "lens_fit_error_px": rms}
    data = {"created": datetime.now().isoformat(timespec="seconds"),
            "units": "mm", "image_size": list(sizes[0]), "square_mm": square_mm,
            "frame": "x right, y away from you, z up; origin on the desk at the board centre",
            "TOP": cam(sources[0], sizes[0], K1, D1, R1, t1, report["rms_top"]),
            "SIDE": cam(sources[1], sizes[1], K2, D2, R2, t2, report["rms_side"]),
            "stereo_error_px": report["rms_stereo"], "origin_error_px": origin_err,
            "views": {k: v for k, v in report.items() if k.startswith("views")}}
    CALIB_FILE.write_text(json.dumps(data, indent=2))
    print("Wrote", CALIB_FILE)


def main():
    ap = argparse.ArgumentParser(description="Calibrate the two cameras with a ChArUco board.")
    ap.add_argument("mode", choices=["board", "run"])
    ap.add_argument("cameras", nargs="*", help="TOP and SIDE camera numbers (run mode)")
    ap.add_argument("--square", type=float, default=SQUARE_MM, help="measured square size in mm")
    a = ap.parse_args()
    if a.mode == "board":
        write_board_pdf(FOLDER / "charuco_board.pdf")
        return
    if len(a.cameras) != 2:
        print("Give two camera numbers, TOP first:  python calibrate.py run 1 2 --square 30.0")
        sys.exit(1)
    run([int(c) if c.isdigit() else c for c in a.cameras], a.square)


if __name__ == "__main__":
    main()
