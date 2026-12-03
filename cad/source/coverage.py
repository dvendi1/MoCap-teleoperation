"""Pinhole check: does each camera see the hand workspace, and how many pixels per mm?
World frame: X right, Y away from the user, Z up, origin on the desk under the workspace centre (mm)."""
import itertools
import numpy as np

W, H = 1280, 800
F = (W / 2) / np.tan(np.radians(35))          # 70 deg horizontal FOV -> ~914 px

# Cradle geometry relative to the pivot (cradle frame: x = pivot axis, z = optical axis at tilt 0)
CAM_IN_CRADLE = np.array([27.0, 0.0, 50.6])     # board centre + ~15 mm to the lens's optical centre


def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def camera_pose(pivot_world, base_axes, tilt_deg, board_rot90=False):
    """base_axes: 3x3, columns = world directions of cradle x (pivot), y, z (optical axis at tilt 0).
    Returns camera centre, and camera axes (right, down, forward) in world."""
    R = base_axes @ rot_x(np.radians(tilt_deg))
    centre = pivot_world + R @ CAM_IN_CRADLE
    fwd = R[:, 2]
    right, down = R[:, 0], np.cross(R[:, 2], R[:, 0])
    if board_rot90:                       # board turned 90 deg on its standoffs
        right, down = down, -right
    return centre, np.stack([right, down, fwd])


def project(points, centre, axes):
    rel = (points - centre) @ axes.T
    u = F * rel[:, 0] / rel[:, 2] + W / 2
    v = F * rel[:, 1] / rel[:, 2] + H / 2
    return u, v, rel[:, 2]


def box(lo, hi):
    return np.array(list(itertools.product(*zip(lo, hi))), float)


WS_C = np.array([0.0, 0.0, 180.0])            # workspace centre
WS = box(WS_C - 125, WS_C + 125)              # where the pinch point can go (25 cm cube)
# whole hand around the pinch point: wrist ~180 mm toward the user, knuckles +-60 sideways, +-50 up/down
HAND = box(WS_C + [-125 - 60, -125 - 180, -125 - 50], WS_C + [125 + 60, 125 + 30, 125 + 50])


def report(name, centre, axes):
    print(f"\n{name}: camera at {np.round(centre)}  looking {np.round(axes[2], 2)}")
    for label, pts in [("pinch workspace", WS), ("whole hand", HAND)]:
        u, v, z = project(pts, centre, axes)
        inside = np.mean((u >= 0) & (u <= W) & (v >= 0) & (v <= H)) * 100
        print(f"  {label:16s} u {u.min():6.0f}..{u.max():6.0f}  v {v.min():6.0f}..{v.max():6.0f}"
              f"  depth {z.min():4.0f}..{z.max():4.0f} mm  corners inside {inside:3.0f}%")
    d = np.linalg.norm(WS_C - centre)
    print(f"  distance to centre {d:.0f} mm -> {F / d:.2f} px/mm "
          f"(75 mm knuckle span = {75 * F / d:.0f} px; farthest corner {75 * F / project(WS, centre, axes)[2].max():.0f} px)")
    off = project(WS_C[None], centre, axes)
    print(f"  workspace centre appears at pixel ({off[0][0]:.0f}, {off[1][0]:.0f})")


if __name__ == "__main__":
    import sys
    side_z = float(sys.argv[1]) if len(sys.argv) > 1 else 300     # pivot height on left upright
    side_tilt = float(sys.argv[2]) if len(sys.argv) > 2 else 15
    top_y = float(sys.argv[3]) if len(sys.argv) > 3 else 200       # pivot position along the arm
    top_tilt = float(sys.argv[4]) if len(sys.argv) > 4 else 27
    rot_top = len(sys.argv) > 5 and sys.argv[5] == "rot"

    # SIDE: base on left upright's +X face (x = -510). Cradle z = +X, cradle x (pivot) = +Y, y = z x x
    ax_side = np.column_stack([[0, 1, 0], [0, 0, 1], [1, 0, 0]])   # x=+Y, y=+Z, z=+X  (right-handed)
    assert np.isclose(np.linalg.det(ax_side), 1)
    piv_side = np.array([-510 + 6 + 25, 0, side_z])
    # positive tilt about cradle x (+Y) turns the optical axis toward -y = down
    c, a = camera_pose(piv_side, ax_side, side_tilt)
    report(f"SIDE (tilt {side_tilt} deg down, pivot z={side_z})", c, a)

    # TOP: base on arm bottom face (z = 700). Cradle z = -Z (down), cradle x (pivot) = +X
    ax_top = np.column_stack([[1, 0, 0], [0, -1, 0], [0, 0, -1]])  # x=+X, y=-Y, z=-Z
    assert np.isclose(np.linalg.det(ax_top), 1)
    piv_top = np.array([0, top_y, 700 - 6 - 25])
    c, a = camera_pose(piv_top, ax_top, -top_tilt, board_rot90=rot_top)
    report(f"TOP (tilt {top_tilt} deg back toward you, pivot y={top_y}{', board turned 90' if rot_top else ''})", c, a)
