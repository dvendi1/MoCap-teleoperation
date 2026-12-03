"""Dimensioned build drawing for the all-PLA L-tower."""
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
import rig_pla as rp
from drawing import rect, dim, tilted_mount, WS, LOS

TUBE, EDGE, PRINT2 = "#3c6fd1", "#1d3f86", "#f08a3c"
H = rp.OUT / 2
PX, PY = rp.POST_X, rp.POST_Y
POST_TOP = rp.NODE_H + sum(rp.POST_SEGS) + rp.POST_TOP
BEAM_END = PX + H + rp.CLAMP_PLATE_T + rp.BLOCK_H + sum(rp.BEAM_SEGS)
ARM_END = PY - H - rp.CLAMP_PLATE_T - rp.BLOCK_H - rp.ARM_SEG
BACK_END = PX + rp.NODE_ARM + sum(rp.BACK_FOOT) + 36
LEFT_END = PY - rp.NODE_ARM - sum(rp.LEFT_FOOT) - 36
WC, WH = (0.0, 0.0, 180.0), 100.0


def tube(ax, x0, y0, x1, y1):
    rect(ax, x0, y0, x1, y1, fc=TUBE, ec=EDGE)


def orange(ax, x0, y0, x1, y1, z=3):
    rect(ax, x0, y0, x1, y1, fc=PRINT2, ec="#8a4a16", z=z)


def joints(ax, starts, axis_lo, axis_hi, horizontal):
    """Thin lines where tube sections meet."""
    for s in starts:
        if horizontal:
            ax.plot([s, s], [axis_lo, axis_hi], color="white", lw=1.2, zorder=4)
        else:
            ax.plot([axis_lo, axis_hi], [s, s], color="white", lw=1.2, zorder=4)


def front(ax):
    ax.set_title("FRONT VIEW  (from your chair)", fontsize=11, weight="bold", loc="left")
    orange(ax, PX - 26, 0, PX + rp.NODE_ARM, rp.NODE_H)                          # base node
    tube(ax, PX - H, rp.NODE_H, PX + H, POST_TOP)                                # post
    m = rp.NODE_H
    starts = []
    for L in rp.POST_SEGS:
        m += L
        starts.append(m)
    joints(ax, starts, PX - H, PX + H, False)
    tube(ax, PX + rp.NODE_ARM, rp.FOOT_Z - H, BACK_END - 36, rp.FOOT_Z + H)    # back foot
    orange(ax, BACK_END - 36, 0, BACK_END, 48)
    # elbow clamp + beam
    orange(ax, PX + H, rp.BEAM_Z - 40, PX + H + 8, rp.BEAM_Z + 40)
    orange(ax, PX + H + 8, rp.BEAM_Z - 26, PX + H + 43, rp.BEAM_Z + 26)
    orange(ax, PX - H - 8, rp.BEAM_Z - 40, PX - H, rp.BEAM_Z + 40)
    x0 = PX + H + 43
    tube(ax, x0, rp.BEAM_Z - H, BEAM_END, rp.BEAM_Z + H)
    xs, x = [], x0
    for L in rp.BEAM_SEGS[:-1]:
        x += L
        xs.append(x)
    joints(ax, xs, rp.BEAM_Z - H, rp.BEAM_Z + H, True)
    # tee clamp + side arm (end-on)
    orange(ax, PX - 32, rp.SIDE_Z - 40, PX + 32, rp.SIDE_Z + 40, z=2)
    tube(ax, PX - H, rp.SIDE_Z - H, PX + H, rp.SIDE_Z + H)
    # cameras
    tilted_mount(ax, (PX + H + 31, rp.SIDE_Z), (1, 0), -rp.SIDE_TILT, (0, 1), label_side=1)
    ax.text(PX + 70, rp.SIDE_Z + 50, f"SIDE camera\n{rp.SIDE_TILT:.0f}° down", fontsize=8)
    tilted_mount(ax, (rp.TOP_CAM_X, rp.BEAM_Z - H - 31), (0, -1), 0, (1, 0))
    ax.text(30, rp.BEAM_Z - 70, f"TOP camera\n(tilted {rp.TOP_TILT:.0f}° toward you)", fontsize=8, va="top")
    rect(ax, WC[0] - WH, WC[2] - WH, WC[0] + WH, WC[2] + WH, fc=WS, ec=LOS, lw=0.8, z=1)
    ax.text(WC[0], WC[2], "hand\nworkspace\n20 cm cube", ha="center", va="center", fontsize=8, color=LOS)
    ax.annotate("", xy=(WC[0], WC[2]), xytext=(PX + 100, rp.SIDE_Z - 25),
                arrowprops=dict(arrowstyle="->", color=LOS, lw=1, ls="--"))
    # dimensions
    dim(ax, (PX, POST_TOP), (rp.TOP_CAM_X, POST_TOP), f"{rp.TOP_CAM_X - PX:.0f} post to top camera", 40)
    dim(ax, (BEAM_END, 0), (BEAM_END, rp.BEAM_Z - H), f"{rp.BEAM_Z - H:.0f} to beam underside", -60)
    dim(ax, (PX - H - 8, 0), (PX - H - 8, rp.SIDE_Z), f"{rp.SIDE_Z:.0f} to side arm centre", 40)
    dim(ax, (PX - H - 8, 0), (PX - H - 8, POST_TOP), f"{POST_TOP:.0f} overall height", 110)
    dim(ax, (PX - 26, 0), (BACK_END, 0), f"{BACK_END - PX + 26:.0f} back foot", -50)
    dim(ax, (WC[0] + WH, 0), (WC[0] + WH, WC[2]), f"{WC[2]:.0f}", -40)
    ax.set_xlim(PX - 260, BEAM_END + 150)
    ax.set_ylim(-140, POST_TOP + 110)


def side(ax):
    ax.set_title("SIDE VIEW  (from the right; you sit on the left)", fontsize=11, weight="bold", loc="left")
    orange(ax, PY - rp.NODE_ARM, 0, PY + 26, rp.NODE_H)
    tube(ax, PY - H, rp.NODE_H, PY + H, POST_TOP)
    tube(ax, LEFT_END + 36, rp.FOOT_Z - H, PY - rp.NODE_ARM, rp.FOOT_Z + H)     # left foot
    orange(ax, LEFT_END, 0, LEFT_END + 36, 48)
    # beam end-on with its clamps
    orange(ax, PY - 26, rp.BEAM_Z - 26, PY + 26, rp.BEAM_Z + 26)
    tube(ax, PY - H, rp.BEAM_Z - H, PY + H, rp.BEAM_Z + H)
    # tee clamp + side arm
    orange(ax, PY - H - 8, rp.SIDE_Z - 40, PY - H, rp.SIDE_Z + 40)
    orange(ax, PY - H - 43, rp.SIDE_Z - 26, PY - H - 8, rp.SIDE_Z + 26)
    orange(ax, PY + H, rp.SIDE_Z - 40, PY + H + 8, rp.SIDE_Z + 40)
    tube(ax, ARM_END, rp.SIDE_Z - H, PY - H - 43, rp.SIDE_Z + H)
    orange(ax, rp.SIDE_CAM_Y - 40, rp.SIDE_Z - 32, rp.SIDE_CAM_Y + 40, rp.SIDE_Z + 32, z=5)
    ax.text(rp.SIDE_CAM_Y, rp.SIDE_Z + 45, "SIDE camera clamp", fontsize=8, ha="center")
    # top camera under the beam (seen from the side it tilts toward you)
    cam, d = tilted_mount(ax, (PY, rp.BEAM_Z - H - 31), (0, -1), rp.TOP_TILT, (1, 0), label_side=-1)
    ax.annotate("", xy=(WC[1], WC[2]), xytext=cam, arrowprops=dict(arrowstyle="->", color=LOS, lw=1, ls="--"))
    rect(ax, WC[1] - WH, WC[2] - WH, WC[1] + WH, WC[2] + WH, fc=WS, ec=LOS, lw=0.8, z=1)
    ax.annotate("you sit here", xy=(LEFT_END - 10, 260), xytext=(LEFT_END - 210, 260), fontsize=9,
                arrowprops=dict(arrowstyle="->", color="#444"), va="center")
    dim(ax, (rp.SIDE_CAM_Y, rp.SIDE_Z - 32), (PY, rp.SIDE_Z - 32), f"{PY - rp.SIDE_CAM_Y:.0f}", -60)
    dim(ax, (LEFT_END, 0), (PY + 26, 0), f"{PY + 26 - LEFT_END:.0f} left foot", -50)
    dim(ax, (0, 0), (PY, 0), f"{PY:.0f} post behind\nworkspace centre", -110)
    ax.set_xlim(LEFT_END - 230, PY + 200)
    ax.set_ylim(-170, POST_TOP + 110)


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "out_pla"
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(17, 9.6), gridspec_kw=dict(width_ratios=[1.45, 1]))
    for a in (a1, a2):
        a.set_aspect("equal")
        a.axis("off")
    front(a1)
    side(a2)
    fig.suptitle("All-PLA hand tracking rig  -  40 mm printed tubes, clamp-on branches and camera mounts  (mm)",
                 fontsize=13, weight="bold", x=0.02, ha="left")
    fig.text(0.02, 0.02, "Blue = printed tube sections (white lines = joints).  Orange = printed nodes, clamps and "
             "camera mounts.  Clamps slide along the tubes, so these heights are adjustable.  "
             "Clamp the feet to the desk.", fontsize=9, color="#444")
    fig.tight_layout(rect=(0, 0.04, 1, 0.95))
    fig.savefig(f"{out}/build_drawing.png", dpi=130)
    fig.savefig(f"{out}/build_drawing.pdf")
