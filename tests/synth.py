"""Synthetic cameras matching the PLA rig, used to test calibrate.py and hand_pose.py without hardware."""
import sys, numpy as np, cv2
from _paths import TMP          # puts tracker/ and cad/source/ on the import path
import render_pla
W, H = 1280, 800

def true_cameras():
    cams = []
    Ks = [np.array([[905.0, 0, 652], [0, 903.0, 391], [0, 0, 1]]), np.array([[921.0, 0, 633], [0, 919.0, 408], [0, 0, 1]])]
    Ds = [np.array([-0.09, 0.06, 0.0008, -0.0004, 0.0]), np.array([-0.07, 0.04, -0.0006, 0.0005, 0.0])]
    for (name, (c, ax)), K, D in zip(render_pla.poses().items(), Ks, Ds):
        R = ax                       # rows: right, down, forward = world->camera rotation
        t = -R @ c
        cams.append(dict(name=name, K=K, D=D, R=R, t=t, C=c))
    return cams

_rays = {}
def rays(cam):
    key = cam["name"]
    if key not in _rays:
        u, v = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
        pts = np.stack([u.ravel(), v.ravel()], 1).reshape(-1, 1, 2)
        n = cv2.undistortPoints(pts, cam["K"], cam["D"]).reshape(-1, 2)
        _rays[key] = np.hstack([n, np.ones((len(n), 1))])         # camera-frame directions
    return _rays[key]

def render_board(cam, board_img, px_per_mm, margin_px, R_bw, t_bw, rng):
    """Image of the printed board (board->world pose R_bw, t_bw) as seen by `cam`."""
    d_w = rays(cam) @ cam["R"]                 # = (R^T d)^T
    o_b = R_bw.T @ (cam["C"] - t_bw)
    d_b = d_w @ R_bw                           # world -> board directions
    s = -o_b[2] / d_b[:, 2]
    pb = o_b[None, :] + s[:, None] * d_b
    mx = (pb[:, 0] * px_per_mm + margin_px).reshape(H, W).astype(np.float32)
    my = (pb[:, 1] * px_per_mm + margin_px).reshape(H, W).astype(np.float32)
    bad = (s <= 0).reshape(H, W)
    mx[bad] = -1; my[bad] = -1
    img = cv2.remap(board_img, mx, my, cv2.INTER_AREA if False else cv2.INTER_LINEAR,
                    borderMode=cv2.BORDER_CONSTANT, borderValue=70)
    img = cv2.GaussianBlur(img, (3, 3), 0.8)
    img = np.clip(img.astype(np.float32) * 0.8 + 20 + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)
    return img

def unit(v):
    return v / np.linalg.norm(v)

def project(cam, X):
    rv, _ = cv2.Rodrigues(cam["R"])
    p, _ = cv2.projectPoints(X.reshape(-1, 1, 3), rv, cam["t"], cam["K"], cam["D"])
    return p.reshape(-1, 2)

def rot(axis, deg):
    rv = np.array(axis, float); rv = rv / np.linalg.norm(rv) * np.radians(deg)
    return cv2.Rodrigues(rv)[0]
