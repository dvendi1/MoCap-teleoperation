#!/usr/bin/env python3
"""
desk_test.py - Step 1 desk test for the two-camera hand tracker.

What it does
  * Shows your cameras side by side.
  * Runs Google's MediaPipe Hand Landmarker on each picture and draws the
    21 hand points, with the thumb tip and index tip drawn larger.
  * Shows the numbers you need to judge each camera position: camera speed,
    how often the hand is found, how much the fingertip points jitter,
    how big your hand is in the picture, focus sharpness and brightness.
  * SPACE saves a snapshot of every camera plus those numbers to a log file.

How to run it (in a terminal, inside this folder, with the virtual
environment switched on - see the walkthrough):
  python desk_test.py --find      show each camera one at a time to learn its number
  python desk_test.py 1           test one camera (camera number 1); handy for focusing
  python desk_test.py 1 2         test two cameras: the first number is TOP, the second is SIDE

Keys while the test window is open:
  SPACE  save a snapshot + numbers       E / D  exposure longer / shorter
  A      back to automatic exposure      S      open a camera's settings window (Windows only)
  R      reset "best sharpness"          Q      quit
"""

import argparse
import csv
import platform
import sys
import threading
import time
import urllib.request
from collections import deque
from datetime import datetime
from pathlib import Path

try:
    import cv2
    import numpy as np
    import mediapipe as mp
except ImportError as err:
    print("\nPython can't find a package it needs:", err)
    print("Did you switch on the virtual environment and run 'pip install mediapipe'?")
    print("(See step 3 of the walkthrough.)\n")
    sys.exit(1)


# ----------------------------------------------------------------------------
# Settings you might want to change
# ----------------------------------------------------------------------------
WIDTH, HEIGHT, FPS = 1280, 800, 100   # full sensor of the OV9281, fastest mode
NAMES = ["TOP", "SIDE"]               # first camera number = TOP, second = SIDE

FOLDER = Path(__file__).resolve().parent
MODEL_PATH = FOLDER / "hand_landmarker.task"
RESULTS_DIR = FOLDER / "desk_test_results"
MODEL_URLS = [
    "https://huggingface.co/litert-community/MediaPipe-HandLandmarker-Full/resolve/main/hand_landmarker.task",
    "https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task",
]

PANEL_W, PANEL_H = 640, 400   # size of each camera picture on screen
INFO_H = 200                  # height of the text area under each picture
BAR_H = 100                   # height of the help bar at the bottom
WINDOW = "Desk test  (Q to quit)"
SYSTEM = platform.system()    # "Windows", "Linux" or "Darwin" (Mac)

# Colours are Blue, Green, Red in OpenCV
GREEN, YELLOW, RED = (80, 200, 80), (0, 210, 240), (70, 70, 235)
WHITE, GREY = (235, 235, 235), (150, 150, 150)
FONT = cv2.FONT_HERSHEY_SIMPLEX

# Which hand points are joined by lines (MediaPipe's 21-point hand)
HAND_LINES = [(0, 1), (1, 2), (2, 3), (3, 4),            # thumb
              (0, 5), (5, 6), (6, 7), (7, 8),            # index finger
              (9, 10), (10, 11), (11, 12),               # middle finger
              (13, 14), (14, 15), (15, 16),              # ring finger
              (0, 17), (17, 18), (18, 19), (19, 20),     # little finger
              (5, 9), (9, 13), (13, 17)]                 # across the knuckles
THUMB_TIP, INDEX_TIP, INDEX_KNUCKLE, PINKY_KNUCKLE = 4, 8, 5, 17


# ----------------------------------------------------------------------------
# Opening cameras
# ----------------------------------------------------------------------------
def camera_backend():
    """Pick the camera system that works best on this kind of computer."""
    if SYSTEM == "Windows":
        return cv2.CAP_DSHOW
    if SYSTEM == "Linux":
        return cv2.CAP_V4L2
    if SYSTEM == "Darwin":
        return cv2.CAP_AVFOUNDATION
    return cv2.CAP_ANY


def open_camera(source):
    """Open one camera and ask for fast compressed (MJPEG) video at full size.
    Returns the camera, or None if nothing answers at that number."""
    cap = cv2.VideoCapture(source, camera_backend())
    if not cap.isOpened():
        cap.release()
        return None
    mjpg = cv2.VideoWriter_fourcc(*"MJPG")
    cap.set(cv2.CAP_PROP_FOURCC, mjpg)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, FPS)
    cap.set(cv2.CAP_PROP_FOURCC, mjpg)   # ask again: some drivers forget it after a size change
    return cap


def fourcc_text(cap):
    code = int(cap.get(cv2.CAP_PROP_FOURCC))
    text = "".join(chr((code >> (8 * i)) & 0xFF) for i in range(4))
    return text if text.isprintable() and text.strip() else "?"


# Exposure is handled differently on Windows and Linux.
#   Windows (DirectShow): value is a power of two in seconds, e.g. -8 = 1/256 s = 3.9 ms
#   Linux (V4L2):         value is in units of 0.1 ms, e.g. 30 = 3.0 ms
AUTO_ON = {"Windows": 1, "Linux": 3}.get(SYSTEM)
AUTO_OFF = {"Windows": 0, "Linux": 1}.get(SYSTEM)


def exposure_text(value):
    if value is None:
        return "auto"
    if SYSTEM == "Windows":
        return f"{value:.0f}  (= {1000 * 2.0 ** value:.1f} ms)"
    return f"{value:.0f}  (= {value / 10:.1f} ms)"


def next_exposure(value, longer):
    if SYSTEM == "Windows":
        return min(0, value + 1) if longer else max(-13, value - 1)
    value = max(1, int(round(value)))
    if longer:
        return max(value + 1, int(round(value * 1.25)))
    return max(1, min(value - 1, int(round(value / 1.25))))


class CameraReader:
    """Reads frames from one camera in the background, so the camera always
    runs at full speed and we can simply grab the newest picture."""

    def __init__(self, name, source):
        self.name, self.source = name, source
        self.cap = open_camera(source)
        if self.cap is None:
            raise RuntimeError(f"Could not open camera {source}. "
                               "Run 'python desk_test.py --find' to see which numbers work.")
        self.width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.format = fourcc_text(self.cap)
        self.exposure = self.cap.get(cv2.CAP_PROP_EXPOSURE)
        self.lock = threading.Lock()
        self.new_frame = threading.Condition(self.lock)   # lets other threads wait for the next picture
        self.requests = deque()          # camera setting changes waiting to be applied
        self.frame, self.frame_id, self.frame_time = None, 0, 0.0
        self.fps, self.bad_reads = 0.0, 0
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def request(self, prop, value):
        """Ask for a camera setting change; it is applied between frames."""
        self.requests.append((prop, value))

    def _loop(self):
        count, t0 = 0, time.monotonic()
        while self.running:
            while self.requests:
                prop, value = self.requests.popleft()
                self.cap.set(prop, value)
                self.exposure = self.cap.get(cv2.CAP_PROP_EXPOSURE)
            ok, frame = self.cap.read()
            now = time.monotonic()
            if not ok or frame is None:
                self.bad_reads += 1
                time.sleep(0.01)
                continue
            self.bad_reads = 0
            if frame.ndim == 2:                      # plain grey picture -> 3 channels
                frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
            with self.lock:
                self.frame, self.frame_time = frame, now
                self.frame_id += 1
                self.new_frame.notify_all()
            count += 1
            if now - t0 >= 1.0:
                self.fps = count / (now - t0)
                count, t0 = 0, now

    def latest(self):
        with self.lock:
            return self.frame, self.frame_id, self.frame_time

    def wait_newer(self, frame_id, timeout=0.1):
        """Sleep until there is a picture newer than `frame_id` (or `timeout` seconds pass).
        Wakes the moment the picture arrives, so no time is lost polling."""
        with self.lock:
            self.new_frame.wait_for(lambda: self.frame_id != frame_id or not self.running, timeout)

    def stop(self):
        self.running = False
        with self.lock:
            self.new_frame.notify_all()
        self.thread.join(timeout=2)
        self.cap.release()


# ----------------------------------------------------------------------------
# The hand model
# ----------------------------------------------------------------------------
def get_model():
    """Download Google's hand model the first time (about 8 MB)."""
    if MODEL_PATH.exists() and MODEL_PATH.stat().st_size > 1_000_000:
        return MODEL_PATH
    print("Downloading the hand model (about 8 MB, first run only)...")
    part = MODEL_PATH.with_suffix(".part")
    for url in MODEL_URLS:
        try:
            urllib.request.urlretrieve(url, part)
            if part.stat().st_size > 1_000_000:
                part.replace(MODEL_PATH)
                print("  done.\n")
                return MODEL_PATH
        except Exception as err:                    # no internet, blocked site, ...
            print(f"  could not download from {url.split('/')[2]}: {err}")
    print("\nPlease download the model by hand from this link:")
    print("  " + MODEL_URLS[0])
    print(f"and save it in this folder as:\n  {MODEL_PATH}\nThen run the program again.\n")
    sys.exit(1)


def make_landmarker(model_path):
    options = mp.tasks.vision.HandLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=str(model_path)),
        running_mode=mp.tasks.vision.RunningMode.VIDEO,
        num_hands=1,                         # only your controlling hand
        min_hand_detection_confidence=0.5,
        min_hand_presence_confidence=0.5,
        min_tracking_confidence=0.5,
    )
    return mp.tasks.vision.HandLandmarker.create_from_options(options)


# ----------------------------------------------------------------------------
# The numbers shown under each picture
# ----------------------------------------------------------------------------
class Stats:
    def __init__(self):
        self.found = deque()          # (time, hand found?) for the last 3 seconds
        self.tips = deque()           # (time, thumb x, thumb y, index x, index y) for the last 1 second
        self.done = deque()           # times of processed frames, for tracking speed
        self.landmarks = None
        self.sharpness = None
        self.best_sharpness = 0.0
        self.brightness = 0.0
        self.washed_out = 0.0
        self.hand_size = None
        self.at_edge = False

    def update(self, now, frame, landmarks):
        h, w = frame.shape[:2]
        self.landmarks = landmarks
        self.done.append(now)
        self.found.append((now, landmarks is not None))
        while self.done and now - self.done[0] > 1.0:
            self.done.popleft()
        while self.found and now - self.found[0][0] > 3.0:
            self.found.popleft()

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # Focus: how crisp the middle of the picture is (bigger = sharper)
        centre = gray[h // 3: 2 * h // 3, w // 3: 2 * w // 3]
        sharp = float(cv2.Laplacian(centre, cv2.CV_64F).var())
        self.sharpness = sharp if self.sharpness is None else 0.7 * self.sharpness + 0.3 * sharp
        self.best_sharpness = max(self.best_sharpness, self.sharpness)

        # Brightness: measured on the hand if we can see it, else the middle
        region = centre
        if landmarks is not None:
            xs = [lm.x * w for lm in landmarks]
            ys = [lm.y * h for lm in landmarks]
            pad_x, pad_y = 0.2 * (max(xs) - min(xs)), 0.2 * (max(ys) - min(ys))
            x0, x1 = int(max(0, min(xs) - pad_x)), int(min(w, max(xs) + pad_x))
            y0, y1 = int(max(0, min(ys) - pad_y)), int(min(h, max(ys) + pad_y))
            if x1 - x0 > 4 and y1 - y0 > 4:
                region = gray[y0:y1, x0:x1]
        self.brightness = float(region.mean())
        self.washed_out = float((region >= 250).mean() * 100)

        while self.tips and now - self.tips[0][0] > 1.0:
            self.tips.popleft()
        if landmarks is None:
            self.hand_size, self.at_edge = None, False
            return

        def px(i):
            return landmarks[i].x * w, landmarks[i].y * h

        # Hand size: distance across the knuckles (index to little finger), in pixels
        (ax, ay), (bx, by) = px(INDEX_KNUCKLE), px(PINKY_KNUCKLE)
        self.hand_size = ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5

        # Edge warning: any point within 3% of the picture border
        self.at_edge = any(lm.x < 0.03 or lm.x > 0.97 or lm.y < 0.03 or lm.y > 0.97
                           for lm in landmarks)

        # Fingertip jitter: how far the tips wander around their average spot
        self.tips.append((now, *px(THUMB_TIP), *px(INDEX_TIP)))

    def found_percent(self):
        if not self.found:
            return 0.0
        return 100.0 * sum(1 for _, f in self.found if f) / len(self.found)

    def tracking_fps(self):
        return float(len(self.done))

    def jitter(self):
        """Measured over the last second; only shown while the hand is in view."""
        if self.landmarks is None or len(self.tips) < 10 or self.tips[-1][0] - self.tips[0][0] < 0.5:
            return None
        arr = np.array([t[1:] for t in self.tips])
        spread = arr.std(axis=0)                     # thumb x, thumb y, index x, index y
        thumb = (spread[0] ** 2 + spread[1] ** 2) ** 0.5
        index = (spread[2] ** 2 + spread[3] ** 2) ** 0.5
        return float((thumb + index) / 2)


def grade(value, good, ok, higher_is_better=True):
    """Green / yellow / red for a number. These are rough rules of thumb."""
    if value is None:
        return GREY
    if higher_is_better:
        return GREEN if value >= good else YELLOW if value >= ok else RED
    return GREEN if value <= good else YELLOW if value <= ok else RED


# ----------------------------------------------------------------------------
# Drawing
# ----------------------------------------------------------------------------
def draw_hand(img, landmarks):
    h, w = img.shape[:2]
    pts = [(int(lm.x * w), int(lm.y * h)) for lm in landmarks]
    for a, b in HAND_LINES:
        cv2.line(img, pts[a], pts[b], (255, 200, 0), 2, cv2.LINE_AA)
    for i, p in enumerate(pts):
        cv2.circle(img, p, 3, (255, 255, 255), -1, cv2.LINE_AA)
    cv2.circle(img, pts[THUMB_TIP], 8, (0, 140, 255), 2, cv2.LINE_AA)   # thumb tip: orange ring
    cv2.circle(img, pts[INDEX_TIP], 8, (255, 0, 255), 2, cv2.LINE_AA)   # index tip: pink ring


def text(img, msg, pos, colour=WHITE, scale=0.55, thick=1):
    """Text on a dark box so it is readable on any picture (works the same on OpenCV 4 and 5)."""
    (w, h), base = cv2.getTextSize(msg, FONT, scale, thick)
    x, y = pos
    cv2.rectangle(img, (x - 4, y - h - 5), (x + w + 4, y + base + 3), (0, 0, 0), -1)
    cv2.putText(img, msg, pos, FONT, scale, colour, thick, cv2.LINE_AA)


def camera_panel(reader, stats, frame):
    """One camera's picture with the hand drawn on it, plus its numbers underneath."""
    if frame is None:
        img = np.zeros((PANEL_H, PANEL_W, 3), np.uint8)
        text(img, "Waiting for picture...", (20, PANEL_H // 2), YELLOW, 0.8, 2)
    else:
        img = cv2.resize(frame, (PANEL_W, PANEL_H), interpolation=cv2.INTER_AREA)
        # grey box = the area used for the focus number
        cv2.rectangle(img, (PANEL_W // 3, PANEL_H // 3), (2 * PANEL_W // 3, 2 * PANEL_H // 3),
                      GREY, 1)
        if stats.landmarks is not None:
            draw_hand(img, stats.landmarks)
    text(img, reader.name, (12, 34), WHITE, 1.0, 2)

    info = np.full((INFO_H, PANEL_W, 3), 32, np.uint8)
    jit, size = stats.jitter(), stats.hand_size
    lines = [
        (f"{reader.name} = camera {reader.source}   {reader.width}x{reader.height} {reader.format}",
         WHITE),
        (f"Camera speed: {reader.fps:.0f} frames/s    Tracking: {stats.tracking_fps():.0f} frames/s",
         grade(reader.fps, 80, 45)),
        (f"Hand found: {stats.found_percent():.0f}% of the last 3 s",
         grade(stats.found_percent(), 95, 80)),
        ("Fingertip jitter: " + (f"{jit:.1f} px" if jit is not None else "--")
         + "   (hold your hand still)", grade(jit, 2.0, 4.0, higher_is_better=False)),
        ("Hand size: " + (f"{size:.0f} px across the knuckles" if size is not None else "--"),
         grade(size, 100, 60)),
        (f"Focus sharpness: {stats.sharpness or 0:.0f}   (best so far {stats.best_sharpness:.0f})",
         WHITE),
        (f"Brightness: {stats.brightness:.0f} of 255    Washed out: {stats.washed_out:.1f}%",
         RED if stats.washed_out > 5 or not 40 <= stats.brightness <= 220
         else YELLOW if stats.washed_out > 1 or not 70 <= stats.brightness <= 190 else GREEN),
    ]
    if reader.bad_reads > 20:
        lines.append(("NO SIGNAL - check the cable or try another USB port", RED))
    elif stats.at_edge:
        lines.append(("HAND AT EDGE OF PICTURE - part of it may be cut off", RED))
    for i, (msg, colour) in enumerate(lines):
        cv2.putText(info, msg, (12, 24 + i * 24), FONT, 0.52, colour, 1, cv2.LINE_AA)
    return np.vstack([img, info])


def help_bar(width, exposure, message):
    bar = np.full((BAR_H, width, 3), 15, np.uint8)
    rows = [("SPACE save snapshot   E/D exposure longer/shorter   A auto exposure", GREY),
            ("S camera settings (Windows)   R reset best sharpness   Q quit", GREY),
            (f"Exposure: {exposure_text(exposure)}", WHITE),
            (message, YELLOW)]
    for i, (msg, colour) in enumerate(rows):
        if msg:
            cv2.putText(bar, msg, (12, 20 + i * 23), FONT, 0.48, colour, 1, cv2.LINE_AA)
    return bar


# ----------------------------------------------------------------------------
# Saving snapshots
# ----------------------------------------------------------------------------
LOG_COLUMNS = ["snapshot", "time", "camera", "camera_number", "camera_fps", "tracking_fps",
               "hand_found_pct", "fingertip_jitter_px", "hand_size_px", "focus_sharpness",
               "brightness", "washed_out_pct", "hand_at_edge", "exposure"]


def save_snapshot(number, readers, stats, frames, exposure):
    RESULTS_DIR.mkdir(exist_ok=True)
    stamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    log = RESULTS_DIR / "log.csv"
    new_file = not log.exists()
    with open(log, "a", newline="") as f:
        writer = csv.writer(f)
        if new_file:
            writer.writerow(LOG_COLUMNS)
        for reader, st, frame in zip(readers, stats, frames):
            if frame is not None:
                cv2.imwrite(str(RESULTS_DIR / f"snapshot{number:03d}_{reader.name}.png"), frame)
            jit = st.jitter()
            writer.writerow([number, stamp, reader.name, reader.source, f"{reader.fps:.0f}",
                             f"{st.tracking_fps():.0f}", f"{st.found_percent():.0f}",
                             "" if jit is None else f"{jit:.2f}",
                             "" if st.hand_size is None else f"{st.hand_size:.0f}",
                             f"{st.sharpness or 0:.0f}", f"{st.brightness:.0f}",
                             f"{st.washed_out:.1f}", "yes" if st.at_edge else "no",
                             exposure_text(exposure)])


# ----------------------------------------------------------------------------
# Mode 1: find which number each camera has
# ----------------------------------------------------------------------------
def find_cameras(max_number=10):
    print("\nLooking for cameras (numbers 0 to 9)...")
    print("A window opens for each camera found. Wave at the cameras to see which one it is.")
    print("Press any key in the window for the next camera, or Q to stop.\n")
    found = []
    for number in range(max_number):
        cap = open_camera(number)
        if cap is None:
            continue
        ok, frame = cap.read()
        if not ok or frame is None:
            cap.release()
            continue
        width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        found.append(number)
        print(f"  Camera {number}: {width}x{height} {fourcc_text(cap)}")
        title = f"Camera {number}"
        count, t0, fps, key = 0, time.monotonic(), 0.0, -1
        while True:
            ok, frame = cap.read()
            if ok and frame is not None:
                count += 1
                now = time.monotonic()
                if now - t0 >= 1.0:
                    fps, count, t0 = count / (now - t0), 0, now
                if frame.ndim == 2:
                    frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
                show = cv2.resize(frame, (640, max(1, int(640 * frame.shape[0] / frame.shape[1]))))
                text(show, f"This is camera {number}", (15, 45), YELLOW, 1.2, 3)
                text(show, f"{width}x{height}   {fps:.0f} frames/s", (15, 85), WHITE, 0.7, 2)
                text(show, "Any key = next camera    Q = stop", (15, show.shape[0] - 20),
                     WHITE, 0.6, 1)
                cv2.imshow(title, show)
            key = cv2.waitKey(1)
            if key not in (-1, 255):           # some systems report "no key" as 255
                break
            try:
                if cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                    break
            except cv2.error:
                break
        cap.release()
        cv2.destroyWindow(title)
        cv2.waitKey(1)
        if key not in (-1, 255) and (key & 0xFF) in (ord("q"), ord("Q"), 27):
            break
    cv2.destroyAllWindows()
    if found:
        print("\nCameras found:", ", ".join(str(n) for n in found))
        print("Now run, for example:  python desk_test.py", " ".join(str(n) for n in found[:2]))
        print("(first number = TOP camera, second number = SIDE camera)\n")
    else:
        print("\nNo cameras found. Check the USB cables, then try again.\n")


# ----------------------------------------------------------------------------
# Mode 2: the desk test
# ----------------------------------------------------------------------------
def run_test(sources):
    model = get_model()
    readers = []
    try:
        for name, source in zip(NAMES, sources):
            print(f"Opening {name} camera ({source})...")
            readers.append(CameraReader(name, source))
            r = readers[-1]
            print(f"  got {r.width}x{r.height} {r.format}")
            if r.format != "MJPG":
                print("  Note: the camera did not switch to MJPG, so it may be slow.")
    except RuntimeError as err:
        print("\n" + str(err) + "\n")
        for r in readers:
            r.stop()
        sys.exit(1)

    landmarkers = [make_landmarker(model) for _ in readers]
    stats = [Stats() for _ in readers]
    frames = [None] * len(readers)
    last_ids = [0] * len(readers)
    last_ts = [0] * len(readers)
    exposure = None                      # None = automatic (we have not touched it)
    message, message_until = "", 0.0
    snapshot_number = len(list(RESULTS_DIR.glob("snapshot*_TOP.png"))) if RESULTS_DIR.exists() else 0
    settings_turn = 0

    def say(msg, seconds=3.0):
        nonlocal message, message_until
        message, message_until = msg, time.monotonic() + seconds
        print(msg)

    print("\nTest running. Click on the video window, then use the keys shown at the bottom.\n")
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    try:
        while True:
            # 1. Run the hand model on any new picture from each camera
            for i, reader in enumerate(readers):
                frame, frame_id, frame_time = reader.latest()
                if frame is None or frame_id == last_ids[i]:
                    continue
                last_ids[i] = frame_id
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                timestamp = max(last_ts[i] + 1, int(frame_time * 1000))   # must always increase
                last_ts[i] = timestamp
                result = landmarkers[i].detect_for_video(
                    mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), timestamp)
                hand = result.hand_landmarks[0] if result.hand_landmarks else None
                stats[i].update(time.monotonic(), frame, hand)
                frames[i] = frame

            # 2. Draw everything
            panels = [camera_panel(r, s, f) for r, s, f in zip(readers, stats, frames)]
            screen = np.hstack(panels)
            if time.monotonic() > message_until:
                message = ""
            screen = np.vstack([screen, help_bar(screen.shape[1], exposure, message)])
            cv2.imshow(WINDOW, screen)

            # 3. Keys
            key = cv2.waitKey(1) & 0xFF
            try:
                if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break
            except cv2.error:
                break
            if key in (ord("q"), ord("Q"), 27):
                break
            elif key == ord(" "):
                snapshot_number += 1
                save_snapshot(snapshot_number, readers, stats, frames, exposure)
                say(f"Saved snapshot {snapshot_number} in the desk_test_results folder")
            elif key in (ord("r"), ord("R")):
                for st in stats:
                    st.best_sharpness = 0.0
                say("Best sharpness reset")
            elif key in (ord("e"), ord("E"), ord("d"), ord("D")):
                if AUTO_OFF is None:
                    say("Exposure keys only work on Windows and Linux")
                    continue
                current = exposure if exposure is not None else readers[0].exposure
                if current is None or current == -1 or (SYSTEM == "Linux" and current <= 0):
                    say("Camera did not report its exposure - try S (Windows) or qv4l2 (Linux)")
                    continue
                exposure = next_exposure(current, longer=key in (ord("e"), ord("E")))
                for r in readers:
                    r.request(cv2.CAP_PROP_AUTO_EXPOSURE, AUTO_OFF)
                    r.request(cv2.CAP_PROP_EXPOSURE, exposure)
                say(f"Exposure set to {exposure_text(exposure)}")
            elif key in (ord("a"), ord("A")):
                if AUTO_ON is None:
                    say("Exposure keys only work on Windows and Linux")
                    continue
                for r in readers:
                    r.request(cv2.CAP_PROP_AUTO_EXPOSURE, AUTO_ON)
                exposure = None
                say("Automatic exposure on")
            elif key in (ord("s"), ord("S")):
                if SYSTEM != "Windows":
                    say("The settings window is Windows only. On Linux, use the qv4l2 app.")
                    continue
                reader = readers[settings_turn % len(readers)]
                settings_turn += 1
                reader.request(cv2.CAP_PROP_SETTINGS, 1)
                say(f"Opening settings for the {reader.name} camera (press S again for the next)")
    finally:
        for r in readers:
            r.stop()
        for lm in landmarkers:
            lm.close()
        cv2.destroyAllWindows()
    print("Finished. Snapshots and numbers are in:", RESULTS_DIR)


def main():
    parser = argparse.ArgumentParser(
        description="Desk test for the two-camera hand tracker.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="examples:\n"
               "  python desk_test.py --find\n"
               "  python desk_test.py 1\n"
               "  python desk_test.py 1 2")
    parser.add_argument("cameras", nargs="*",
                        help="one or two camera numbers (first = TOP, second = SIDE)")
    parser.add_argument("--find", action="store_true",
                        help="show each camera one at a time so you can learn its number")
    args = parser.parse_args()

    if args.find:
        find_cameras()
        return
    if not args.cameras:
        parser.print_help()
        print("\nStart with:  python desk_test.py --find\n")
        return
    if len(args.cameras) > 2:
        print("Please give one or two camera numbers, for example:  python desk_test.py 1 2")
        return
    sources = [int(c) if c.isdigit() else c for c in args.cameras]
    run_test(sources)


if __name__ == "__main__":
    main()
