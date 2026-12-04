import sys, time, json, numpy as np, cv2
from _paths import TMP          # puts tracker/ and cad/source/ on the import path
import synth, calibrate as cb
rng = np.random.default_rng(7)
cams = synth.true_cameras()
finder = cb.BoardFinder(30.0)
pxmm, margin = 6.0, 60
board_img = finder.board.generateImage((int(cb.COLS*30*pxmm), int(cb.ROWS*30*pxmm)), marginSize=0)
board_img = cv2.copyMakeBorder(board_img, margin, margin, margin, margin, cv2.BORDER_CONSTANT, value=255)
centre = finder.centre
views, pairs = [[], []], []
t0 = time.time()
mid = np.array([-120.0, 0, 200])          # between the workspace and the side camera
# board poses: face roughly toward the bisector of the two cameras, plus random tilts
for k in range(70):
    target = np.array([0.0, 0, 180]) + rng.uniform([-130, -130, -90], [130, 130, 110])
    look = sum(synth.unit(c["C"] - target) for c in cams) if hasattr(synth, "unit") else None
    n = (cams[0]["C"] - target) / np.linalg.norm(cams[0]["C"] - target) * rng.uniform(0.2, 1.0) + \
        (cams[1]["C"] - target) / np.linalg.norm(cams[1]["C"] - target) * rng.uniform(0.2, 1.0)
    n = n / np.linalg.norm(n)
    z_b = -n                                   # board z points into the paper = away from the viewers
    tmp = np.array([0, 0, 1.0]) if abs(z_b[2]) < 0.9 else np.array([1.0, 0, 0])
    x_b = np.cross(tmp, z_b); x_b /= np.linalg.norm(x_b)
    y_b = np.cross(z_b, x_b)
    R_bw = np.column_stack([x_b, y_b, z_b]) @ synth.rot([0, 0, 1], rng.uniform(-40, 40)) @ synth.rot(rng.normal(size=3), rng.uniform(0, 20))
    t_bw = target - R_bw @ centre
    dets = []
    for c in cams:
        img = synth.render_board(c, board_img, pxmm, margin, R_bw, t_bw, rng)
        dets.append(finder.find(img))
    seen = [d[0] is not None and len(d[0]) >= cb.MIN_CORNERS for d in dets]
    for i in range(2):
        if seen[i]: views[i].append(dets[i])
    if all(seen): pairs.append((dets[0], dets[1]))
print("synthetic views: TOP %d SIDE %d BOTH %d  (%.0fs)" % (len(views[0]), len(views[1]), len(pairs), time.time()-t0))
K1, D1, r1 = cb.calibrate_intrinsics(finder, views[0], (synth.W, synth.H))
K2, D2, r2 = cb.calibrate_intrinsics(finder, views[1], (synth.W, synth.H))
R, T, rs, n = cb.calibrate_stereo(finder, pairs, K1, D1, K2, D2, (synth.W, synth.H))
print("rms TOP %.3f SIDE %.3f stereo %.3f (pairs used %d)" % (r1, r2, rs, n))
print("fx/fy/cx/cy TOP est", np.round([K1[0,0],K1[1,1],K1[0,2],K1[1,2]],1), "true", [905,903,652,391])
print("fx/fy/cx/cy SIDE est", np.round([K2[0,0],K2[1,1],K2[0,2],K2[1,2]],1), "true", [921,919,633,408])
R12_true = cams[1]["R"] @ cams[0]["R"].T; T12_true = cams[1]["t"] - R12_true @ cams[0]["t"]
print("stereo rotation error %.3f deg, translation error %.2f mm (baseline %.0f mm)" % (
    np.degrees(np.arccos(np.clip((np.trace(R @ R12_true.T)-1)/2,-1,1))), np.linalg.norm(T - T12_true), np.linalg.norm(T12_true)))
# origin: board flat on desk, centre at world origin, top edge away
R_bw = cb.R_WB.T; t_bw = -R_bw @ centre     # world = R_WB (board - centre)  ->  board->world: R_WB^T? (R_WB symmetric)
img_top = synth.render_board(cams[0], board_img, pxmm, margin, cb.R_WB, -cb.R_WB @ centre, rng)
img_side = synth.render_board(cams[1], board_img, pxmm, margin, cb.R_WB, -cb.R_WB @ centre, rng)
cv2.imwrite(TMP + "/origin_top.png", img_top); cv2.imwrite(TMP + "/origin_side.png", img_side)
d_top, d_side = finder.find(img_top), finder.find(img_side)
print("origin view corners: TOP", None if d_top[0] is None else len(d_top[0]), " SIDE", None if d_side[0] is None else len(d_side[0]))
(R1, t1), (R2, t2), err = cb.world_from_origin_view(finder, d_top, K1, D1, 0, R, T)
for name, Rr, tt, c in (("TOP", R1, t1, cams[0]), ("SIDE", R2, t2, cams[1])):
    pos = cb.camera_position(Rr, tt)
    print(f"{name}: estimated position {np.round(pos,1)}  true {np.round(c['C'],1)}  error {np.linalg.norm(pos-c['C']):.2f} mm,"
          f" orientation error {np.degrees(np.arccos(np.clip((np.trace(Rr @ c['R'].T)-1)/2,-1,1))):.3f} deg")
cb.CALIB_FILE = cb.Path(TMP + "/calibration_synth.json")
cb.save([1, 2], [(synth.W, synth.H)] * 2, 30.0, K1, D1, K2, D2, R1, t1, R2, t2,
        dict(rms_top=r1, rms_side=r2, rms_stereo=rs, views_top=len(views[0]), views_side=len(views[1]), views_both=n), err)
