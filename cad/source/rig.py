"""Two-camera hand-tracking rig: parametric CAD (CadQuery).

World frame (mm): X to your right, Y away from you, Z up; origin on the desk under the
centre of the hand workspace. Right-handed user: the SIDE camera sits on the left (thumb side).

Printed parts (made in their print orientation, flat side on the bed):
  tilt_base     x2  clamps to any 2020 face with two M5 T-nuts; clevis with pivot + lock bolt
  camera_cradle x2  holds the Arducam board on M2.5 standoffs; fin with pivot hole and +-40 deg lock slot
  corner_brace  x4  big corner bracket, upright -> foot, in front of and behind each upright
"""
import math
import cadquery as cq

# ---------------- frame layout (all 2020 extrusion) ----------------
EXT = 20.0
LEFT_X, RIGHT_X = -620.0, 300.0          # upright centrelines
FOOT_LEN = 400.0                         # feet run front-back (Y)
UPRIGHT_LEN = 800.0
CROSSBAR_Z = 750.0                       # bottom face of crossbar (slides on uprights)
SPAN = RIGHT_X - LEFT_X - EXT            # tie and crossbar length = 900
ARM_LEN = 300.0                          # top-camera arm, runs +Y from the crossbar
TOP_MOUNT_Y, TOP_TILT = 225.0, 28.0      # top camera: position along arm, tilt back toward you
SIDE_MOUNT_Z, SIDE_TILT = 360.0, 18.0    # side camera: height on left upright, tilt down
WORKSPACE_C, WORKSPACE_HALF = (0.0, 0.0, 180.0), 100.0

# ---------------- printed-part dimensions ----------------
M5 = 5.5           # clearance for M5
PIVOT = 5.3        # pivot / lock bolt holes (M5, snug)
BASE_W, BASE_L, BASE_T = 24.0, 48.0, 6.0
PIVOT_H = 25.0     # pivot axis above the base plate top
EAR_T, EAR_R, EAR_GAP = 6.0, 11.0, 0.3
FIN_T, FIN_R = 10.0, 20.0
LOCK_R = 13.0      # lock bolt sits this far below the pivot
SLOT_W, SLOT_SWING = 5.4, 40.0
PLATE_D, PLATE_T = 20.0, 4.0           # pivot -> back of camera plate; plate thickness
PLATE_X0, PLATE_X1, PLATE_HALF_Y = -FIN_T / 2, 52.0, 23.0
BOARD_CX = 27.0                         # board centre along the pivot axis (keeps nuts clear of fin)
BOARD, HOLES34, HOLES28 = 38.0, 34.0, 28.0
M25 = 2.8
WINDOW_HALF = 11.0
STANDOFF = 10.0

EAR_X0 = FIN_T / 2 + EAR_GAP            # 5.3
EAR_X1 = EAR_X0 + EAR_T                 # 11.3


# =====================================================================
# Printed parts
# =====================================================================
def tilt_base():
    """Print plate-down. Local: plate z 0..6, along-extrusion = Y, pivot axis = X at z = 31."""
    pz = BASE_T + PIVOT_H
    plate = (cq.Workplane("XY").box(BASE_W, BASE_L, BASE_T, centered=(True, True, False))
             .edges("|Z").fillet(3))
    ear_profile = (cq.Workplane("YZ").center(0, (BASE_T - 1 + pz) / 2)       # sinks 1 mm into the plate
                   .rect(2 * EAR_R, pz - BASE_T + 1).extrude(EAR_T)
                   .union(cq.Workplane("YZ").center(0, pz).circle(EAR_R).extrude(EAR_T)))
    ears = (ear_profile.translate((EAR_X0, 0, 0))
            .union(ear_profile.translate((-EAR_X1, 0, 0))))
    body = plate.union(ears)
    # pivot + lock holes (along X), T-nut screw holes (vertical)
    for z in (pz, pz - LOCK_R):
        body = body.cut(cq.Workplane("YZ").center(0, z).circle(PIVOT / 2).extrude(40, both=True))
    body = body.cut(cq.Workplane("XY").pushPoints([(0, 18), (0, -18)]).circle(M5 / 2).extrude(20, both=True))
    # small fillet where the ears meet the plate
    try:
        body = body.edges(cq.selectors.BoxSelector((-11.6, -11.6, BASE_T - 0.1), (11.6, 11.6, BASE_T + 0.1))).fillet(1.5)
    except Exception:
        pass
    return body


def slot_2d(r, half_w, a0, a1):
    """Arc slot in the YZ plane (centre at origin), angles in degrees from +Y toward +Z."""
    def p(rr, a):
        return (rr * math.cos(math.radians(a)), rr * math.sin(math.radians(a)))
    am = (a0 + a1) / 2
    return (cq.Workplane("YZ").moveTo(*p(r + half_w, a0))
            .threePointArc(p(r + half_w, am), p(r + half_w, a1))
            .threePointArc(_endcap(r, half_w, a1, +1), p(r - half_w, a1))
            .threePointArc(p(r - half_w, am), p(r - half_w, a0))
            .threePointArc(_endcap(r, half_w, a0, -1), p(r + half_w, a0))
            .close())


def _endcap(r, hw, a, sign):
    """Mid-point of the round end cap of an arc slot."""
    c = (r * math.cos(math.radians(a)), r * math.sin(math.radians(a)))
    t = (-math.sin(math.radians(a)) * sign, math.cos(math.radians(a)) * sign)   # tangent, outward
    return (c[0] + hw * t[0], c[1] + hw * t[1])


def camera_cradle():
    """Cradle frame: pivot at origin, pivot axis = X, optical axis = +Z at tilt 0.
    Camera plate z 20..24 (front face at 24); fin x -5..5 reaches down around the pivot."""
    fin = (cq.Workplane("YZ").center(0, PLATE_D / 2).rect(2 * FIN_R, PLATE_D).extrude(FIN_T / 2, both=True)
           .union(cq.Workplane("YZ").circle(FIN_R).extrude(FIN_T / 2, both=True)))
    fin = fin.cut(cq.Workplane("YZ").circle(PIVOT / 2).extrude(20, both=True))
    slot = slot_2d(LOCK_R, SLOT_W / 2, -90 - SLOT_SWING, -90 + SLOT_SWING).extrude(20, both=True)
    fin = fin.cut(slot)

    plate = (cq.Workplane("XY", origin=(0, 0, PLATE_D))
             .center((PLATE_X0 + PLATE_X1) / 2, 0)
             .rect(PLATE_X1 - PLATE_X0, 2 * PLATE_HALF_Y).extrude(PLATE_T)
             .edges("|Z").fillet(2))
    body = plate.union(fin)
    # cable window behind the board, standoff holes (34 and 28 mm patterns), zip-tie slots
    body = body.cut(cq.Workplane("XY", origin=(BOARD_CX, 0, 0)).rect(2 * WINDOW_HALF, 2 * WINDOW_HALF)
                    .extrude(100, both=True).edges("|Z").fillet(2))
    pts = [(BOARD_CX + sx * h / 2, sy * h / 2) for h in (HOLES34, HOLES28) for sx in (-1, 1) for sy in (-1, 1)]
    body = body.cut(cq.Workplane("XY").pushPoints(pts).circle(M25 / 2).extrude(100, both=True))
    body = body.cut(cq.Workplane("XY").pushPoints([(49.0, 6.0), (49.0, -6.0)]).rect(4.0, 2.0)
                    .extrude(100, both=True))
    # strengthening fillet along the fin / plate joint
    try:
        body = body.edges(cq.selectors.BoxSelector((FIN_T / 2 - 0.1, -FIN_R, PLATE_D - 0.1),
                                                   (FIN_T / 2 + 0.1, FIN_R, PLATE_D + 0.1))).fillet(3)
    except Exception:
        pass
    return body


def corner_brace():
    """Big printed corner bracket for upright -> foot (replaces a small L bracket).
    Local: u along the foot (away from the upright), v up the upright, w across the 20 mm face.
    Built with w as Z so it prints lying on one web."""
    LEG, T, WEB = 80.0, 5.0, 4.0
    outline = [(0, 0), (LEG, 0), (LEG, T), (T, LEG), (0, LEG)]
    web = cq.Workplane("XY").polyline(outline).close().extrude(WEB)
    legs = (cq.Workplane("XY").box(LEG, T, 20, centered=False)
            .union(cq.Workplane("XY").box(T, LEG, 20, centered=False)))
    body = legs.union(web).union(web.translate((0, 0, 20 - WEB)))
    # screw holes on the leg centreline (w = 10): horizontal leg holes run along v, vertical leg along u
    for d in (25.0, 65.0):
        body = body.cut(cq.Workplane("XZ", origin=(d, 0, 10)).circle(M5 / 2).extrude(-20, both=True))
        body = body.cut(cq.Workplane("YZ", origin=(0, d, 10)).circle(M5 / 2).extrude(20, both=True))
    return body


# =====================================================================
# Bought parts / placeholders for the assembly
# =====================================================================
def extrusion(length):
    """Simplified 2020 profile along +Z, 0..length."""
    prof = cq.Workplane("XY").rect(EXT, EXT).extrude(length)
    slots = cq.Workplane("XY")
    for ang in (0, 90, 180, 270):
        s = (cq.Workplane("XY").center(EXT / 2 - 3, 0).rect(6.2, 6.2).extrude(length)
             .rotate((0, 0, 0), (0, 0, 1), ang))
        prof = prof.cut(s)
    return prof.cut(cq.Workplane("XY").circle(2.1).extrude(length))


def bar(p0, axis, length):
    """Extrusion starting at p0 (centre of its end face) running along +axis ('X','Y','Z')."""
    e = extrusion(length)
    if axis == "X":
        e = e.rotate((0, 0, 0), (0, 1, 0), 90)
    elif axis == "Y":
        e = e.rotate((0, 0, 0), (1, 0, 0), -90)
    return e.translate(p0)


def l_bracket(corner, d1, d2, w=18.0, leg=20.0, t=3.0):
    """Inside-corner L bracket. d1, d2: unit axis vectors along the two faces, pointing away from the corner."""
    def boxspan(a_dir, a_len, b_dir, b_len):
        c = cross(d1, d2)
        lo, hi = list(corner), list(corner)
        for vec, ln in ((a_dir, a_len), (b_dir, b_len)):
            for i in range(3):
                if vec[i]:
                    end = corner[i] + vec[i] * ln
                    lo[i], hi[i] = min(lo[i], end), max(hi[i], end)
        for i in range(3):
            if c[i]:
                lo[i], hi[i] = corner[i] - w / 2, corner[i] + w / 2
        return cq.Workplane("XY").box(*(h - l for l, h in zip(lo, hi)), centered=False).translate(tuple(lo))
    return boxspan(d1, leg, d2, t).union(boxspan(d2, leg, d1, t))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def camera_board():
    """Arducam B0332 stand-in: 38x38 board on standoffs, M12 holder and lens (cradle frame)."""
    z0 = PLATE_D + PLATE_T
    standoffs = (cq.Workplane("XY", origin=(0, 0, z0))
                 .pushPoints([(BOARD_CX + sx * 17, sy * 17) for sx in (-1, 1) for sy in (-1, 1)])
                 .polygon(6, 5.8).extrude(STANDOFF))
    board = cq.Workplane("XY", origin=(BOARD_CX, 0, z0 + STANDOFF)).rect(BOARD, BOARD).extrude(1.6)
    holder = cq.Workplane("XY", origin=(BOARD_CX, 0, z0 + STANDOFF + 1.6)).rect(16, 16).extrude(10)
    lens = cq.Workplane("XY", origin=(BOARD_CX, 0, z0 + STANDOFF + 11.6)).circle(7).extrude(13)
    return standoffs, board.union(holder), lens


# =====================================================================
# Placement helpers
# =====================================================================
def place(shape, x_dir, y_dir, z_dir, origin):
    """Map a part's local axes onto world axes (each *_dir is a world unit vector) then move it."""
    from OCP.gp import gp_Trsf
    t = gp_Trsf()
    t.SetValues(x_dir[0], y_dir[0], z_dir[0], origin[0],
                x_dir[1], y_dir[1], z_dir[1], origin[1],
                x_dir[2], y_dir[2], z_dir[2], origin[2])
    return cq.Workplane("XY").add(shape.val().moved(cq.Location(t)))


def tilt(shape, deg):
    return shape.rotate((0, 0, 0), (1, 0, 0), deg)


def mount_parts(x_dir, y_dir, z_dir, base_origin, tilt_deg):
    """Return world-placed (base, cradle, standoffs, board, lens) for one camera mount."""
    pz = BASE_T + PIVOT_H
    base = place(tilt_base(), x_dir, y_dir, z_dir, base_origin)
    pivot_world = tuple(base_origin[i] + z_dir[i] * pz for i in range(3))
    out = [base]
    for part in (camera_cradle(), *camera_board()):
        out.append(place(tilt(part, tilt_deg), x_dir, y_dir, z_dir, pivot_world))
    return out


def build_assembly():
    a = cq.Assembly(name="hand_tracking_rig")
    alu, printed, dark, glass = (cq.Color(0.72, 0.74, 0.78), cq.Color(0.95, 0.45, 0.10),
                                 cq.Color(0.10, 0.35, 0.15), cq.Color(0.12, 0.12, 0.14))
    zf = EXT / 2
    # feet (front-back) and uprights
    for name, x in (("left", LEFT_X), ("right", RIGHT_X)):
        a.add(bar((x, -FOOT_LEN / 2, zf), "Y", FOOT_LEN), name=f"foot_{name}", color=alu)
        a.add(bar((x, 0, EXT), "Z", UPRIGHT_LEN), name=f"upright_{name}", color=alu)
    a.add(bar((LEFT_X + zf, 0, zf), "X", SPAN), name="tie", color=alu)
    a.add(bar((LEFT_X + zf, 0, CROSSBAR_Z + zf), "X", SPAN), name="crossbar", color=alu)
    a.add(bar((0, zf, CROSSBAR_Z + zf), "Y", ARM_LEN), name="top_arm", color=alu)

    # printed corner braces, front and back of each upright (sit on the foot's top face)
    cb = corner_brace().translate((0, 0, -10))          # centre the 20 mm width on w = 0
    for name, x in (("left", LEFT_X), ("right", RIGHT_X)):
        for side, ys in (("front", -1), ("back", 1)):
            ud, vd = (0, ys, 0), (0, 0, 1)
            a.add(place(cb, ud, vd, cross(ud, vd), (x, ys * zf, EXT)),
                  name=f"corner_brace_{name}_{side}", color=printed)

    # L brackets at the frame joints
    br = []
    for x, s in ((LEFT_X, 1), (RIGHT_X, -1)):
        xi = x + s * zf                                   # inner face of upright / foot
        br += [l_bracket((xi, 0, EXT), (0, 0, 1), (s, 0, 0)),     # upright inner -> tie top
               l_bracket((xi, -zf, zf), (s, 0, 0), (0, -1, 0)),   # tie front -> foot inner
               l_bracket((xi, zf, zf), (s, 0, 0), (0, 1, 0)),     # tie back -> foot inner
               l_bracket((xi, 0, CROSSBAR_Z), (0, 0, -1), (s, 0, 0)),         # crossbar under
               l_bracket((xi, 0, CROSSBAR_Z + EXT), (0, 0, 1), (s, 0, 0))]    # crossbar over
    br += [l_bracket((-zf, zf, CROSSBAR_Z + zf), (0, 1, 0), (-1, 0, 0)),
           l_bracket((zf, zf, CROSSBAR_Z + zf), (0, 1, 0), (1, 0, 0))]
    for i, b in enumerate(br):
        a.add(b, name=f"l_bracket_{i + 1}", color=cq.Color(0.25, 0.25, 0.28))

    # camera mounts
    # TOP: base under the arm. local x -> -X, y -> +Y (along arm), z -> -Z (down)
    top = mount_parts((-1, 0, 0), (0, 1, 0), (0, 0, -1), (0, TOP_MOUNT_Y, CROSSBAR_Z), TOP_TILT)
    # SIDE: base on the left upright's inner face. local x -> +Y, y -> +Z (along upright), z -> +X
    side = mount_parts((0, 1, 0), (0, 0, 1), (1, 0, 0), (LEFT_X + zf, 0, SIDE_MOUNT_Z), SIDE_TILT)
    for tag, parts in (("top", top), ("side", side)):
        for nm, part, col in zip(("tilt_base", "cradle", "standoffs", "camera", "lens"), parts,
                                 (printed, printed, cq.Color(0.8, 0.65, 0.2), dark, glass)):
            a.add(part, name=f"{tag}_{nm}", color=col)

    # hand workspace (20 cm cube) for reference
    c, h = WORKSPACE_C, WORKSPACE_HALF
    ws = cq.Workplane("XY").box(2 * h, 2 * h, 2 * h).translate(c)
    a.add(ws, name="workspace_20cm", color=cq.Color(0.2, 0.5, 1.0, 0.15))
    return a
