import sys, numpy as np
from _paths import TMP          # puts tracker/ and cad/source/ on the import path
import synth, hand_pose as hp
rng = np.random.default_rng(3)
cams = synth.true_cameras()
calib = hp.Calibration(TMP + "/calibration_synth.json")        # estimated calibration, not the truth
L = np.zeros((21, 3))
L[0] = (0, 0, 0)
L[1:5] = [(25, 25, -5), (45, 40, -12), (65, 47, -20), (85, 42, -32)]          # thumb, tip = 4
L[5:9] = [(90, 22, 0), (115, 22, -10), (125, 20, -25), (118, 16, -42)]        # index, tip = 8
L[9:13] = [(92, 0, 0), (125, 0, -5), (145, 0, -15), (160, 0, -25)]
L[13:17] = [(88, -20, 0), (118, -20, -5), (136, -20, -15), (150, -20, -25)]
L[17:21] = [(80, -38, 0), (102, -38, -5), (116, -38, -12), (128, -38, -20)]
pinch_local = (L[4] + L[8]) / 2
R_A = np.column_stack([(0, 1, 0), (-1, 0, 0), (0, 0, 1)]).astype(float)
P_A = np.array([0, 0, 180.0])
R_move = synth.rot([1, 0.5, 0.2], 30); D_move = np.array([60, -40, 50.0])

def world_points(R, p_pinch, local=L):
    return (R @ (local - pinch_local).T).T + p_pinch

def observe(Xw, noise=1.5):
    return [synth.project(c, Xw) + rng.normal(0, noise, (21, 2)) for c in cams]

def run(mode, timeline):
    tr = hp.PoseTracker(mode); outs = []
    for t, Xw in timeline:
        if Xw is None:
            outs.append(tr.update(t, None)); continue
        a, b = observe(Xw)
        X, err = calib.triangulate(a, b)
        pts = {k: X[k] for k in hp.KEY_POINTS} if err[hp.KEY_POINTS].max() < hp.MAX_REPROJ_PX else None
        outs.append(tr.update(t, pts))
    return tr, outs

def timeline(close_pinch=False):
    tl = []
    for i in range(int(3.6 * 30)):
        t = i / 30
        if t < 1.6:
            R, p, s = R_A, P_A + rng.normal(0, 0.6, 3), 0
        elif t < 2.4:
            s = (t - 1.6) / 0.8
            R = synth.rot([1, 0.5, 0.2], 30 * s) @ R_A; p = P_A + D_move * s
        else:
            R, p, s = R_move @ R_A, P_A + D_move + rng.normal(0, 0.6, 3), 1
        local = L.copy()
        if close_pinch and t > 2.9:              # thumb tip slides onto the index tip (grip closed)
            local[4] = L[8] + (0, 0, 3)
        tl.append((t, world_points(R, p, local)))
    return tl

for mode in ("pinch", "palm"):
    tr, outs = run(mode, timeline())
    t_base = next(o["t"] for o in outs if o.get("baseline_set"))
    end = outs[-1]
    d = np.array(end["pos"]) * 1000
    Rd = hp.np.array(hp.cv2.Rodrigues(np.array(end["rot_deg"]) * np.pi / 180)[0])
    print(f"[{mode}] baseline set at t={t_base:.2f}s  moved {np.round(d,1)} mm (true {D_move})  "
          f"pos error {np.linalg.norm(d - D_move):.1f} mm  rotation error {hp.angle_deg(Rd, R_move):.2f} deg  "
          f"aperture {end['aperture']*1000:.1f} mm (true {np.linalg.norm(L[8]-L[4]):.1f})")
    print("   quaternion xyzw", np.round(end["quat"], 3), " true", np.round(hp.mat_to_quat(R_move), 3))
# pinch mode while the grip closes: orientation should not jump
tr, outs = run("pinch", timeline(close_pinch=True))
q_before = next(o for o in outs if o["t"] >= 2.85)["quat"]; q_after = outs[-1]["quat"]
Rb = hp.cv2.Rodrigues(np.array(next(o for o in outs if o['t'] >= 2.85)["rot_deg"]) * np.pi/180)[0]
Ra = hp.cv2.Rodrigues(np.array(outs[-1]["rot_deg"]) * np.pi/180)[0]
print(f"[pinch, grip closes] orientation change when tips touch: {hp.angle_deg(Ra, Rb):.2f} deg "
      f"(aperture now {outs[-1]['aperture']*1000:.0f} mm)")
# tracking lost for half a second, then a new baseline at the new pose
tl = timeline()
tl = [(t, None if 2.6 < t < 3.1 else X) for t, X in tl]
tr, outs = run("palm", tl)
print("lost frames reported invalid:", all(not o["valid"] for o in outs if 2.6 < o["t"] < 3.1),
      " baseline kept:", outs[-1]["baseline_set"], " pos after return", np.round(np.array(outs[-1]['pos'])*1000, 1))
tr.request_baseline()
t0 = 4.0
for i in range(45):
    a, b = observe(world_points(R_move @ R_A, P_A + D_move + rng.normal(0, 0.6, 3)))
    X, err = calib.triangulate(a, b)
    o = tr.update(t0 + i / 30, {k: X[k] for k in hp.KEY_POINTS})
print("after re-baseline: holding", o["holding"], " pos", np.round(np.array(o["pos"]) * 1000, 1), "mm")
# hand that keeps moving never sets a baseline
tr = hp.PoseTracker()
for i in range(90):
    p = P_A + np.array([40 * np.sin(i / 10), 0, 0])
    a, b = observe(world_points(R_A, p)); X, _ = calib.triangulate(a, b)
    o = tr.update(i / 30, {k: X[k] for k in hp.KEY_POINTS})
print("moving hand: baseline set =", o["baseline_set"], " progress", round(o["hold_progress"], 2))
import json; json.dumps(outs[-1]); print("JSON serialisable: ok")
