"""Run hand_pose.run() end to end with fake cameras + fake MediaPipe (projected synthetic hand), headless."""
import sys, time, types, socket, json, threading, argparse, numpy as np
from _paths import TMP          # puts tracker/ and cad/source/ on the import path
import cv2, mediapipe as mp, synth
SEQ = "--sequential" in sys.argv
WORK_S = 0.015
cams = synth.true_cameras()
from test_hand_pose import L, R_A, P_A, world_points            # reuses the hand model (runs that test's prints too)
start = time.monotonic()
def hand_at(t):
    if t < 2.0: return world_points(R_A, P_A)
    s = min(1.0, (t - 2.0) / 0.7)
    return world_points(synth.rot([0, 0, 1], 20 * s) @ R_A, P_A + np.array([50, 0, 30.0]) * s)

class FakeCap:
    def __init__(self, src, backend=None): self.src = src; self.props = {}
    def isOpened(self): return self.src in (1, 2)
    def set(self, p, v): self.props[p] = v; return True
    def get(self, p):
        return {cv2.CAP_PROP_FRAME_WIDTH: 1280, cv2.CAP_PROP_FRAME_HEIGHT: 800,
                cv2.CAP_PROP_FOURCC: cv2.VideoWriter_fourcc(*"MJPG")}.get(p, -1.0)
    def read(self):
        time.sleep(1 / 60); return True, np.full((800, 1280, 3), 90, np.uint8)
    def release(self): pass
cv2.VideoCapture = FakeCap

class LM:
    def __init__(s, x, y): s.x, s.y, s.z = x, y, 0.0
made = []
class FakeLandmarker:
    def __init__(self): self.cam = cams[len(made)]; made.append(self); self.last = -1; self.busy = False
    def detect_for_video(self, img, ts):
        assert ts > self.last; self.last = ts
        assert self.busy is False, "same landmarker used by two threads at once"; self.busy = True
        time.sleep(WORK_S)                            # pretend to think, like the real model
        self.busy = False
        uv = synth.project(self.cam, hand_at(time.monotonic() - start)) + np.random.normal(0, 1.0, (21, 2))
        return types.SimpleNamespace(hand_landmarks=[[LM(u / 1280, v / 800) for u, v in uv]])
    def close(self): pass
mp.tasks.vision.HandLandmarker.create_from_options = staticmethod(lambda o: FakeLandmarker())

keys = {}
state = {"n": 0}
def waitKey(ms=0):
    state["n"] += 1; time.sleep(0.01)
    t = time.monotonic() - start
    for k, (tk, ch) in list(keys.items()):
        if t >= tk: del keys[k]; return ord(ch)
    return -1
keys.update({1: (3.6, "f"), 2: (5.0, "b"), 3: (6.6, "q")})
time.sleep(0)
shown = {}
cv2.imshow = lambda n, img: shown.__setitem__(n, img.copy()); cv2.waitKey = waitKey
cv2.namedWindow = lambda *a, **k: None; cv2.getWindowProperty = lambda *a, **k: 1.0; cv2.destroyAllWindows = lambda: None

import desk_test, hand_pose as hp
desk_test.MODEL_PATH = desk_test.Path(TMP) / "fake_model.task"   # never touch the real model
open(desk_test.MODEL_PATH, "wb").write(b"0" * 2_000_000)
msgs = []
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); sock.bind(("127.0.0.1", 5055)); sock.settimeout(0.2)
def rx():
    while True:
        try: msgs.append((time.monotonic() - start, json.loads(sock.recvfrom(65536)[0])))
        except socket.timeout:
            if time.monotonic() - start > 8: break
th = threading.Thread(target=rx, daemon=True); th.start()
args = argparse.Namespace(calib=TMP + "/calibration_synth.json", frame="palm", udp="127.0.0.1:5055", no_udp=False,
                          log=TMP + "/pose_log.csv", top=None, side=None, sequential=SEQ, max_error=15.0)
views = []
_orig_draw = hp.draw_screen
hp.draw_screen = lambda v, *a: (views.append(v), _orig_draw(v, *a))[1]
hp.run(args)
th.join()
desk_test.MODEL_PATH.unlink()
cv2.imwrite(TMP + "/hand_pose_screen.png", shown["hand pose"])
print("UDP messages:", len(msgs))
def at(t): return min(msgs, key=lambda m: abs(m[0] - t))[1]
t_first = msgs[0][0]; print("first message at %.2fs" % t_first)
for t in (0.5, 1.6, 3.4, 4.0, 4.4, 5.3, 6.4):
    m = at(t)
    print(f" t={t}: valid {m['valid']} holding {m['holding']} progress {m['hold_progress']:.2f}",
          "pos mm", None if "pos" not in m else np.round(np.array(m["pos"]) * 1000, 1),
          "rot deg", None if "rot_deg" not in m else np.round(m["rot_deg"], 1))
vs = [v for v in views if v]
print("mode:", "sequential" if SEQ else "parallel",
      "| search ms per pair: median %.1f" % np.median([v["search_ms"] for v in vs]),
      "| updates/s: median %.0f" % np.median([v["rate"] for v in vs[5:]]),
      "| camera gap ms: median %.1f max %.1f" % (np.median([v["skew"] for v in vs]) * 1000, max(v["skew"] for v in vs) * 1000),
      "| redraws:", len(vs))
print("log rows:", sum(1 for _ in open(TMP + "/pose_log.csv")) - 1)
