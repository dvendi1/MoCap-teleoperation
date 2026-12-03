"""Dimensioned build drawing (front and side views) of the rig."""
import math
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon, FancyArrowPatch
import rig

ALU, ALU_EDGE, PRINT, WS, LOS = "#c9ced6", "#5b6270", "#f08a3c", "#cfe0fb", "#2a6fdb"
E, zf = rig.EXT, rig.EXT / 2
L, R = rig.LEFT_X, rig.RIGHT_X
CZ = rig.CROSSBAR_Z
UP_TOP = E + rig.UPRIGHT_LEN
WC, WH = rig.WORKSPACE_C, rig.WORKSPACE_HALF


def rect(ax, x0, y0, x1, y1, fc=ALU, ec=ALU_EDGE, lw=1.0, z=2, **kw):
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=fc, ec=ec, lw=lw, zorder=z, **kw))


def dim(ax, p0, p1, text, offset, ext=True, fs=9, color="#222"):
    """Dimension line between p0 and p1, shifted perpendicular by `offset` (mm)."""
    (x0, y0), (x1, y1) = p0, p1
    dx, dy = x1 - x0, y1 - y0
    n = math.hypot(dx, dy)
    nx, ny = -dy / n, dx / n
    a = (x0 + nx * offset, y0 + ny * offset)
    b = (x1 + nx * offset, y1 + ny * offset)
    if ext:
        for (px, py), (qx, qy) in (((x0, y0), a), ((x1, y1), b)):
            ax.plot([px, qx + nx * 6 * (1 if offset > 0 else -1)], [py, qy + ny * 6 * (1 if offset > 0 else -1)],
                    color=color, lw=0.6, zorder=5)
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle="<|-|>", mutation_scale=9, color=color, lw=0.9, zorder=6))
    mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
    ang = math.degrees(math.atan2(dy, dx))
    if ang > 90 or ang < -90:
        ang += 180
    ax.text(mx + nx * 10, my + ny * 10, text, rotation=ang, ha="center", va="center", fontsize=fs,
            color=color, zorder=7, bbox=dict(fc="white", ec="none", pad=0.6, alpha=0.9))


def tilted_mount(ax, pivot, out_dir, tilt_deg, along, label_side=1):
    """Simple 2D symbol for a tilt mount + camera. out_dir: unit vector away from the extrusion face."""
    ox, oy = out_dir
    px, py = pivot
    # base block (plate + ears) from the face to the pivot
    face = (px - ox * 31, py - oy * 31)
    ax_ = (oy, -ox) if along is None else along
    pts = [(face[0] + ax_[0] * 24, face[1] + ax_[1] * 24), (face[0] - ax_[0] * 24, face[1] - ax_[1] * 24),
           (px - ax_[0] * 11, py - ax_[1] * 11), (px + ax_[0] * 11, py + ax_[1] * 11)]
    ax.add_patch(Polygon(pts, fc=PRINT, ec="#8a4a16", lw=0.8, zorder=4))
    # cradle + camera rotated by tilt
    t = math.radians(tilt_deg)
    dx, dy = ox * math.cos(t) - oy * math.sin(t) * label_side, oy * math.cos(t) + ox * math.sin(t) * label_side
    sx, sy = -dy, dx
    def P(a, b):
        return (px + dx * a + sx * b, py + dy * a + sy * b)
    ax.add_patch(Polygon([P(-20, -20), P(20, -20), P(20, 23), P(-20, 23)], fc=PRINT, ec="#8a4a16", lw=0.8, zorder=4))
    ax.add_patch(Polygon([P(34, -19), P(36, -19), P(36, 19), P(34, 19)], fc="#1f5a2a", ec="#123", lw=0.6, zorder=5))
    ax.add_patch(Polygon([P(36, -7), P(60, -7), P(60, 7), P(36, 7)], fc="#222", ec="#000", lw=0.6, zorder=5))
    ax.plot(*P(0, 0), "o", ms=3, color="#333", zorder=6)
    return P(50, 0), (dx, dy)


def front_view(ax):
    ax.set_title("FRONT VIEW  (as seen from your chair)", fontsize=11, weight="bold", loc="left")
    # feet (end-on), tie, uprights, crossbar, arm (end-on)
    for x in (L, R):
        rect(ax, x - zf, 0, x + zf, E)
        rect(ax, x - zf, E, x + zf, UP_TOP)
        rect(ax, x - zf, E, x + zf, E + 80, fc=PRINT, ec="#8a4a16", z=3, alpha=0.85)   # front corner brace
    rect(ax, L + zf, 0, R - zf, E)
    rect(ax, L + zf, CZ, R - zf, CZ + E)
    rect(ax, -zf, CZ, zf, CZ + E, fc="#aeb4bd")
    # workspace
    rect(ax, WC[0] - WH, WC[2] - WH, WC[0] + WH, WC[2] + WH, fc=WS, ec=LOS, lw=0.8, z=1)
    ax.text(WC[0], WC[2], "hand\nworkspace\n20 x 20 x 20 cm", ha="center", va="center", fontsize=8, color=LOS)
    # side camera (on left upright inner face)
    piv = (L + zf + 31, rig.SIDE_MOUNT_Z)
    cam, d = tilted_mount(ax, piv, (1, 0), -rig.SIDE_TILT, (0, 1), label_side=1)
    ax.annotate("", xy=(WC[0], WC[2]), xytext=cam, arrowprops=dict(arrowstyle="->", color=LOS, lw=1, ls="--"))
    ax.text(piv[0] + 10, piv[1] + 45, f"SIDE camera\ntilted {rig.SIDE_TILT:.0f}° down", fontsize=8, va="bottom")
    # top camera (seen from the front it hangs straight down)
    tp = (0, CZ - 31)
    tilted_mount(ax, tp, (0, -1), 0, (1, 0))
    ax.text(30, CZ - 60, "TOP camera\n(on arm, 225 mm\nbehind crossbar)", fontsize=8, va="top")
    # dimensions
    dim(ax, (L - zf, 0), (R + zf, 0), f"{R - L + E:.0f} overall", -100)
    dim(ax, (L + zf, 0), (R - zf, 0), f"tie and crossbar {rig.SPAN:.0f} each", -45)
    dim(ax, (R + zf, E), (R + zf, UP_TOP), f"uprights {rig.UPRIGHT_LEN:.0f}", -45)
    dim(ax, (R + zf, 0), (R + zf, CZ), f"{CZ:.0f} to crossbar underside", -105)
    dim(ax, (L - zf, 0), (L - zf, rig.SIDE_MOUNT_Z), f"{rig.SIDE_MOUNT_Z:.0f} to side pivot", 45)
    dim(ax, (L, UP_TOP), (0, UP_TOP), f"{-L:.0f}", 30)
    dim(ax, (0, UP_TOP), (R, UP_TOP), f"{R:.0f}", 30)
    dim(ax, (WC[0] + WH, 0), (WC[0] + WH, WC[2]), f"{WC[2]:.0f}", -40)
    ax.text(0, UP_TOP + 75, "centre of workspace", ha="center", fontsize=7, color="#555")
    ax.plot([0, 0], [WC[2], UP_TOP + 65], color="#999", lw=0.6, ls="-.")
    ax.set_xlim(L - 200, R + 240)
    ax.set_ylim(-160, UP_TOP + 120)


def side_view(ax):
    ax.set_title("SIDE VIEW  (from the right; you sit on the left)", fontsize=11, weight="bold", loc="left")
    F2 = rig.FOOT_LEN / 2
    rect(ax, -F2, 0, F2, E)                                   # foot
    rect(ax, -zf, E, zf, UP_TOP)                              # upright
    rect(ax, -zf, 0, zf, E, fc="#aeb4bd")                     # tie end-on
    rect(ax, -zf, CZ, zf, CZ + E, fc="#aeb4bd")               # crossbar end-on
    rect(ax, zf, CZ, zf + rig.ARM_LEN, CZ + E)                # arm
    for s in (-1, 1):                                         # corner braces
        ax.add_patch(Polygon([(s * zf, E), (s * (zf + 80), E), (s * (zf + 80), E + 5), (s * (zf + 5), E + 80),
                              (s * zf, E + 80)], fc=PRINT, ec="#8a4a16", lw=0.8, zorder=3))
    rect(ax, WC[1] - WH, WC[2] - WH, WC[1] + WH, WC[2] + WH, fc=WS, ec=LOS, lw=0.8, z=1)
    # top camera: base under the arm, tilted back toward you
    piv = (rig.TOP_MOUNT_Y, CZ - 31)
    cam, d = tilted_mount(ax, piv, (0, -1), rig.TOP_TILT, (1, 0), label_side=-1)
    ax.annotate("", xy=(WC[1], WC[2]), xytext=cam, arrowprops=dict(arrowstyle="->", color=LOS, lw=1, ls="--"))
    ax.text(piv[0] + 30, piv[1] - 30, f"TOP camera\ntilted {rig.TOP_TILT:.0f}°\ntoward you", fontsize=8, va="top")
    # side camera seen from the side: small box at its height
    rect(ax, -24, rig.SIDE_MOUNT_Z - 24, 24, rig.SIDE_MOUNT_Z + 24, fc=PRINT, ec="#8a4a16", z=4)
    ax.text(-40, rig.SIDE_MOUNT_Z, "SIDE camera\n(on far upright)", fontsize=8, ha="right", va="center")
    ax.annotate("you sit here", xy=(-F2 - 10, 260), xytext=(-F2 - 200, 260), fontsize=9,
                arrowprops=dict(arrowstyle="->", color="#444"), va="center")
    dim(ax, (-F2, 0), (F2, 0), f"feet {rig.FOOT_LEN:.0f}", -60)
    dim(ax, (zf, CZ + E), (zf + rig.ARM_LEN, CZ + E), f"arm {rig.ARM_LEN:.0f}", 35)
    dim(ax, (0, CZ + E), (rig.TOP_MOUNT_Y, CZ + E), f"{rig.TOP_MOUNT_Y:.0f}", 80)
    dim(ax, (-F2, E), (-F2, E + 80), "80", 30, fs=7)
    ax.set_xlim(-F2 - 230, F2 + 200)
    ax.set_ylim(-140, UP_TOP + 120)


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "out"
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(17, 9.6), gridspec_kw=dict(width_ratios=[1.35, 1]))
    for a in (a1, a2):
        a.set_aspect("equal")
        a.axis("off")
    front_view(a1)
    side_view(a2)
    fig.suptitle("Two-camera hand tracking rig  -  2020 aluminium extrusion + printed mounts  (all dimensions mm)",
                 fontsize=13, weight="bold", x=0.02, ha="left")
    fig.text(0.02, 0.02, "Orange = 3D printed.  Grey = 2020 extrusion.  Blue box = where your pinch point moves.  "
             "Dashed arrows = camera line of sight.  Side camera on the LEFT = thumb side of a right hand.",
             fontsize=9, color="#444")
    fig.tight_layout(rect=(0, 0.04, 1, 0.95))
    fig.savefig(f"{out}/build_drawing.png", dpi=130)
    fig.savefig(f"{out}/build_drawing.pdf")
