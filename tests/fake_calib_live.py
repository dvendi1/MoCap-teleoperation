import sys, time, numpy as np, cv2
from _paths import TMP          # puts tracker/ and cad/source/ on the import path
import synth, calibrate as cb
rng = np.random.default_rng(11)
cams = synth.true_cameras(); finder = cb.BoardFinder(30.0)
pxmm, margin = 6.0, 60
bimg = finder.board.generateImage((int(cb.COLS*30*pxmm), int(cb.ROWS*30*pxmm)), marginSize=0)
bimg = cv2.copyMakeBorder(bimg, margin, margin, margin, margin, cv2.BORDER_CONSTANT, value=255)
frames = []
for k in range(24):
    target = np.array([0.0, 0, 180]) + rng.uniform([-130, -130, -90], [130, 130, 110])
    n = sum((c["C"] - target) / np.linalg.norm(c["C"] - target) * rng.uniform(0.2, 1) for c in cams); n /= np.linalg.norm(n)
    z = -n; tmp = np.array([0, 0, 1.0]); x = np.cross(tmp, z); x /= np.linalg.norm(x); y = np.cross(z, x)
    R = np.column_stack([x, y, z]) @ synth.rot([0, 0, 1], rng.uniform(-40, 40)) @ synth.rot(rng.normal(size=3), rng.uniform(0, 20))
    t = target - R @ finder.centre
    frames.append([cv2.cvtColor(synth.render_board(c, bimg, pxmm, margin, R, t, rng), cv2.COLOR_GRAY2BGR) for c in cams])
origin = [cv2.cvtColor(synth.render_board(c, bimg, pxmm, margin, cb.R_WB, -cb.R_WB @ finder.centre, rng), cv2.COLOR_GRAY2BGR) for c in cams]
HOLD = 0.8
start = None
class FakeCap:
    def __init__(s, src, backend=None): s.src = src
    def isOpened(s): return s.src in (1, 2)
    def set(s, p, v): return True
    def get(s, p): return {cv2.CAP_PROP_FRAME_WIDTH: 1280, cv2.CAP_PROP_FRAME_HEIGHT: 800, cv2.CAP_PROP_FOURCC: cv2.VideoWriter_fourcc(*"MJPG")}.get(p, -1.0)
    def read(s):
        time.sleep(1 / 30)
        t = time.monotonic() - start if start else 0
        k = int(t / HOLD)
        return True, (frames[k][s.src - 1] if k < len(frames) else origin[s.src - 1]).copy()
    def release(s): pass
cv2.VideoCapture = FakeCap
T_C = len(frames) * HOLD + 0.3
keys = [(T_C, "c"), (T_C + 1.5, "o"), (T_C + 2.5, "q")]
def waitKey(ms=0):
    time.sleep(0.005)
    t = time.monotonic() - start
    if keys and t >= keys[0][0]: return ord(keys.pop(0)[1])
    return -1
shown = {}
cv2.imshow = lambda n, i: shown.__setitem__(n, i.copy()); cv2.waitKey = waitKey
cv2.namedWindow = lambda *a, **k: None; cv2.destroyAllWindows = lambda: None
cb.CALIB_FILE = cb.Path(TMP + "/calibration_live.json")
start = time.monotonic()
cb.run([1, 2], 30.0)
cv2.imwrite(TMP + "/calib_screen.png", shown["calibrate"])
import json; d = json.loads(open(TMP + "/calibration_live.json").read())
for n, c in (("TOP", cams[0]), ("SIDE", cams[1])):
    R, t = np.array(d[n]["R"]), np.array(d[n]["t"])
    print(n, "position error %.1f mm" % np.linalg.norm(-R.T @ t - c["C"]), " lens fit %.2f px" % d[n]["lens_fit_error_px"])
print("views", d["views"], "stereo error %.2f px" % d["stereo_error_px"])
