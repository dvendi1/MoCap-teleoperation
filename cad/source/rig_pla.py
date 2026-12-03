"""All-PLA two-camera hand-tracking rig (Bambu A1 / P1S / X1, 256 mm build height).

Compact "L-tower": one post at the back-left corner, an overhead beam for the TOP camera, a short arm
for the SIDE camera, and an L-shaped foot. Built from 40 mm square tubes that plug together.

Joint: each tube has a socket at one end and a plug at the other. Two M4 screws in the socket's pads
(threading through captive nuts) push the plug into the opposite corner, so the joint can't wobble.
Branches and camera mounts are clamp-on (two plates + four M4 bolts around the tube) and can slide.

World frame (mm): X right, Y away from you, Z up, origin on the desk under the workspace centre.
"""
import cadquery as cq
import rig                                   # camera cradle, tilt geometry, helpers

# ---------------- tube system ----------------
OUT, WALL = 40.0, 2.4
IN = OUT - 2 * WALL                          # 35.2 socket / bore
PLUG = IN - 0.6                              # 34.6 (0.3 mm clearance per side)
PLUG_WALL, PLUG_L = 3.0, 30.0
PIN = PLUG - 2 * PLUG_WALL                   # plug bore 28.6
SOCK_L = 31.0                                # pad height = socket depth
PAD_W, PAD_T = 16.0, 7.0
SCREW_Z = SOCK_L / 2
M4, NUT_W, NUT_T = 4.4, 7.4, 3.6             # clearance hole, nut slot width / thickness
M4_HEX = 7.4 / 0.866                         # hex pocket across corners

# ---------------- layout ----------------
POST_X, POST_Y = -630.0, 225.0               # post centreline
NODE_H, NODE_ARM = 52.0, 52.0                # base node height; socket faces 52 mm from post axis
FOOT_Z = 24.0                                # feet axis height
POST_SEGS = [220.0, 220.0, 200.0]            # plus a 125 mm top section without plug
POST_TOP = 125.0
BEAM_SEGS = [220.0, 220.0, 220.0]
ARM_SEG = 220.0
BACK_FOOT = [200.0, 200.0]
LEFT_FOOT = [220.0]
BEAM_Z = 770.0                               # beam centreline (underside 750)
SIDE_Z = 355.0                               # side arm centreline = side camera pivot height
TOP_CAM_X, SIDE_CAM_Y = 0.0, 20.0            # camera clamp centres
TOP_TILT, SIDE_TILT = 28.0, 18.0
CLAMP_PLATE_T, CLAMP_ALONG, CLAMP_ACROSS = 8.0, 80.0, 64.0
BOLT_ACROSS, BOLT_ALONG = 27.0, 32.0
BLOCK, BLOCK_H = 52.0, 35.0                  # branch clamp socket block


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def plug_at(z0, solid_base=False):
    """Hollow square plug standing on z0, with a 45-degree inner funnel so it prints without support."""
    p = cq.Workplane("XY", origin=(0, 0, z0)).rect(PLUG, PLUG).extrude(PLUG_L).edges("|Z").fillet(1.0)
    p = p.faces(">Z").chamfer(0.8)                       # lead-in on the plug tip
    p = p.cut(cq.Workplane("XY", origin=(0, 0, z0)).rect(PIN, PIN).extrude(PLUG_L + 1))
    if not solid_base:
        h = (IN - PIN) / 2
        ring = (cq.Workplane("XY", origin=(0, 0, z0 - h)).rect(IN, IN).extrude(h)
                .cut(cq.Workplane("XY", origin=(0, 0, z0 - h)).rect(IN, IN)
                     .workplane(offset=h).rect(PIN, PIN).loft()))
        p = p.union(ring)
    return p


def set_screw_pads(body, z_top):
    """Two pads (on +X and +Y faces) with M4 holes and captive-nut slots open at the pad top."""
    for ang in (0, 90):
        pad = box(OUT / 2 - 0.5, OUT / 2 + PAD_T, -PAD_W / 2, PAD_W / 2, 0, z_top)
        hole = cq.Workplane("YZ").center(0, SCREW_Z).circle(M4 / 2).extrude(OUT / 2 + PAD_T + 2)
        c = OUT / 2 + PAD_T / 2
        slot = box(c - NUT_T / 2, c + NUT_T / 2, -NUT_W / 2, NUT_W / 2, SCREW_Z - NUT_W / 2, z_top + 1)
        body = (body.union(pad.rotate((0, 0, 0), (0, 0, 1), ang))
                .cut(hole.rotate((0, 0, 0), (0, 0, 1), ang))
                .cut(slot.rotate((0, 0, 0), (0, 0, 1), ang)))
    return body


def segment(L, plug=True):
    """Tube section, socket at z=0 (on the bed), plug on top. Effective length L = mouth to shoulder."""
    body = (cq.Workplane("XY").rect(OUT, OUT).extrude(L).edges("|Z").fillet(2.0)
            .cut(cq.Workplane("XY").rect(IN, IN).extrude(L + 1)))
    body = set_screw_pads(body, SOCK_L)
    if plug:
        body = body.union(plug_at(L))
    return body


def base_node():
    """L-shaped foot node: plug up for the post, sockets toward +X (back foot) and -Y (left foot)."""
    a = OUT / 2 + 4                                       # 24
    body = (box(-a, a, -a, a, 0, NODE_H).union(box(0, NODE_ARM, -a, a, 0, NODE_H))
            .union(box(-a, a, -NODE_ARM, 0, 0, NODE_H)))
    body = body.union(plug_at(NODE_H, solid_base=True))
    z0 = FOOT_Z - PLUG / 2                                # socket floor so the plug axis sits at 24
    z1 = z0 + IN + 0.8                                    # 0.8 mm headroom for the bridged ceiling
    body = body.cut(box(NODE_ARM - SOCK_L, NODE_ARM + 1, -IN / 2, IN / 2, z0, z1))
    body = body.cut(box(-IN / 2, IN / 2, -NODE_ARM - 1, -NODE_ARM + SOCK_L, z0, z1))
    zc = (z1 + NODE_H) / 2                                # middle of the ceiling
    s = NODE_ARM - SCREW_Z                                # 36.5
    w = a - (a - IN / 2) / 2                              # middle of the side wall
    # +X socket: screw down through the ceiling (nut slides in from the +Y face) and sideways from -Y
    body = body.cut(cq.Workplane("XY", origin=(s, 0, z1 - 1)).circle(M4 / 2).extrude(NODE_H))
    body = body.cut(box(s - NUT_W / 2, s + NUT_W / 2, -NUT_W / 2, a + 1, zc - NUT_T / 2, zc + NUT_T / 2))
    body = body.cut(cq.Workplane("XZ", origin=(s, 0, FOOT_Z)).circle(M4 / 2).extrude(a + 2))
    body = body.cut(box(s - NUT_W / 2, s + NUT_W / 2, -w - NUT_T / 2, -w + NUT_T / 2, FOOT_Z - NUT_W / 2, NODE_H + 1))
    # -Y socket: screw down through the ceiling (nut slides in from the -X face) and sideways from +X
    body = body.cut(cq.Workplane("XY", origin=(0, -s, z1 - 1)).circle(M4 / 2).extrude(NODE_H))
    body = body.cut(box(-a - 1, NUT_W / 2, -s - NUT_W / 2, -s + NUT_W / 2, zc - NUT_T / 2, zc + NUT_T / 2))
    body = body.cut(cq.Workplane("YZ", origin=(0, -s, FOOT_Z)).circle(M4 / 2).extrude(a + 2))
    body = body.cut(box(w - NUT_T / 2, w + NUT_T / 2, -s - NUT_W / 2, -s + NUT_W / 2, FOOT_Z - NUT_W / 2, NODE_H + 1))
    return body


def clamp_holes(body, across, along, depth=50):
    pts = [(sx * across, sy * along) for sx in (-1, 1) for sy in (-1, 1)]
    return body.cut(cq.Workplane("XY").pushPoints(pts).circle(M4 / 2).extrude(depth, both=True))


def branch_clamp():
    """Clamp plate (inner face z=0 on the tube) with a socket block for a branch tube.
    Local x = across the tube, y = along the tube, socket opens toward +z."""
    plate = (cq.Workplane("XY").box(CLAMP_ACROSS, CLAMP_ALONG, CLAMP_PLATE_T, centered=(True, True, False))
             .edges("|Z").fillet(3))
    blk = cq.Workplane("XY", origin=(0, 0, CLAMP_PLATE_T)).rect(BLOCK, BLOCK).extrude(BLOCK_H).edges("|Z").fillet(2)
    body = clamp_holes(plate.union(blk), BOLT_ACROSS, BOLT_ALONG)
    top = CLAMP_PLATE_T + BLOCK_H
    floor = CLAMP_PLATE_T + 4
    body = body.cut(box(-IN / 2, IN / 2, -IN / 2, IN / 2, floor, top + 1))
    zs = floor + SCREW_Z
    c = IN / 2 + (BLOCK - IN) / 4                         # middle of the block wall
    for ang in (0, 90):
        hole = cq.Workplane("YZ").center(0, zs).circle(M4 / 2).extrude(BLOCK / 2 + 2)
        slot = box(c - NUT_T / 2, c + NUT_T / 2, -NUT_W / 2, NUT_W / 2, zs - NUT_W / 2, top + 1)
        body = body.cut(hole.rotate((0, 0, 0), (0, 0, 1), ang)).cut(slot.rotate((0, 0, 0), (0, 0, 1), ang))
    return body


def clamp_back():
    """Plain back plate with hex nut pockets (pockets face up when printing = outward in use).
    Local x = across, y = along."""
    plate = (cq.Workplane("XY").box(CLAMP_ACROSS, CLAMP_ALONG, CLAMP_PLATE_T, centered=(True, True, False))
             .edges("|Z").fillet(3))
    plate = clamp_holes(plate, BOLT_ACROSS, BOLT_ALONG)
    pts = [(sx * BOLT_ACROSS, sy * BOLT_ALONG) for sx in (-1, 1) for sy in (-1, 1)]
    return plate.cut(cq.Workplane("XY", origin=(0, 0, CLAMP_PLATE_T - 3.4)).pushPoints(pts)
                     .polygon(6, M4_HEX).extrude(4))


def tilt_clamp():
    """Camera tilt base as a clamp plate. Local x = pivot axis = along the tube, y = across."""
    T = rig.BASE_T
    pz = T + rig.PIVOT_H
    plate = (cq.Workplane("XY").box(CLAMP_ALONG, CLAMP_ACROSS, T, centered=(True, True, False))
             .edges("|Z").fillet(3))
    ear = (cq.Workplane("YZ").center(0, (T - 1 + pz) / 2).rect(2 * rig.EAR_R, pz - T + 1).extrude(rig.EAR_T)
           .union(cq.Workplane("YZ").center(0, pz).circle(rig.EAR_R).extrude(rig.EAR_T)))
    body = plate.union(ear.translate((rig.EAR_X0, 0, 0))).union(ear.translate((-rig.EAR_X1, 0, 0)))
    for z in (pz, pz - rig.LOCK_R):
        body = body.cut(cq.Workplane("YZ").center(0, z).circle(rig.PIVOT / 2).extrude(40, both=True))
    return clamp_holes(body, BOLT_ALONG, BOLT_ACROSS)


def foot_cap():
    """End block with a plug: closes a foot and stands on the desk. Prints block-down, plug up."""
    return box(-24, 24, -24, 24, 0, 36).edges("|Z").fillet(2).union(plug_at(36, solid_base=True))


# =====================================================================
# Assembly
# =====================================================================
def frame_parts():
    """List of (name, local part builder result, x_dir, y_dir, z_dir, origin, kind)."""
    P = []
    zf = OUT / 2
    # base node (local = world orientation)
    P.append(("base_node", base_node(), (1, 0, 0), (0, 1, 0), (0, 0, 1), (POST_X, POST_Y, 0), "print"))
    # post: sockets down, plugs up; pads face +Y and -X
    m = NODE_H
    for i, L in enumerate(POST_SEGS + [POST_TOP]):
        last = i == len(POST_SEGS)
        P.append((f"post_{i + 1}", segment(L, plug=not last), (0, 1, 0), (-1, 0, 0), (0, 0, 1),
                  (POST_X, POST_Y, m), "print"))
        m += L
    # elbow clamp (+X face) and its back plate (-X face) at the beam height
    P.append(("elbow_clamp", branch_clamp(), (0, 1, 0), (0, 0, 1), (1, 0, 0), (POST_X + zf, POST_Y, BEAM_Z), "print"))
    P.append(("elbow_back", clamp_back(), (0, -1, 0), (0, 0, 1), (-1, 0, 0), (POST_X - zf, POST_Y, BEAM_Z), "print"))
    # tee clamp (-Y face) for the side arm and its back plate (+Y face)
    P.append(("tee_clamp", branch_clamp(), (1, 0, 0), (0, 0, 1), (0, -1, 0), (POST_X, POST_Y - zf, SIDE_Z), "print"))
    P.append(("tee_back", clamp_back(), (-1, 0, 0), (0, 0, 1), (0, 1, 0), (POST_X, POST_Y + zf, SIDE_Z), "print"))
    # beam: plugs point back toward the post (-X); pads face up (+Z) and back (+Y)
    x = POST_X + zf + CLAMP_PLATE_T + BLOCK_H              # elbow socket mouth = first shoulder
    for i, L in enumerate(BEAM_SEGS):
        x += L
        P.append((f"beam_{i + 1}", segment(L), (0, 0, 1), (0, 1, 0), (-1, 0, 0), (x, POST_Y, BEAM_Z), "print"))
    # side arm: plug points back toward the post (+Y); pads face -X and up
    y = POST_Y - zf - CLAMP_PLATE_T - BLOCK_H - ARM_SEG
    P.append(("side_arm", segment(ARM_SEG), (-1, 0, 0), (0, 0, 1), (0, 1, 0), (POST_X, y, SIDE_Z), "print"))
    # feet
    x = POST_X + NODE_ARM
    for i, L in enumerate(BACK_FOOT):
        x += L
        P.append((f"back_foot_{i + 1}", segment(L), (0, 0, 1), (0, 1, 0), (-1, 0, 0), (x, POST_Y, FOOT_Z), "print"))
    P.append(("back_foot_cap", foot_cap(), (0, 0, 1), (0, 1, 0), (-1, 0, 0), (x + 36, POST_Y, FOOT_Z), "print"))
    y = POST_Y - NODE_ARM
    for i, L in enumerate(LEFT_FOOT):
        y -= L
        P.append((f"left_foot_{i + 1}", segment(L), (-1, 0, 0), (0, 0, 1), (0, 1, 0), (POST_X, y, FOOT_Z), "print"))
    P.append(("left_foot_cap", foot_cap(), (-1, 0, 0), (0, 0, 1), (0, 1, 0), (POST_X, y - 36, FOOT_Z), "print"))
    return P


def camera_parts():
    """Camera clamps, back plates, cradles and stand-in cameras, world-placed."""
    zf = OUT / 2
    pz = rig.BASE_T + rig.PIVOT_H
    out = []
    # TOP: clamp under the beam. local x (pivot) -> -X, y -> +Y, z -> -Z (down)
    top = ((-1, 0, 0), (0, 1, 0), (0, 0, -1), (TOP_CAM_X, POST_Y, BEAM_Z - zf), TOP_TILT)
    # SIDE: clamp on the arm's +X face. local x (pivot) -> -Y, y -> -Z, z -> +X ; negative tilt = look down
    side = ((0, -1, 0), (0, 0, -1), (1, 0, 0), (POST_X + zf, SIDE_CAM_Y, SIDE_Z), -SIDE_TILT)
    for tag, (xd, yd, zd, org, tilt_deg) in (("top", top), ("side", side)):
        out.append((f"{tag}_tilt_clamp", rig.place(tilt_clamp(), xd, yd, zd, org)))
        piv = tuple(org[i] + zd[i] * pz for i in range(3))
        for nm, part in zip(("cradle", "standoffs", "camera", "lens"),
                            (rig.camera_cradle(), *rig.camera_board())):
            out.append((f"{tag}_{nm}", rig.place(rig.tilt(part, tilt_deg), xd, yd, zd, piv)))
    # back plates on the opposite faces (local x across, y along, z outward)
    out.append(("top_clamp_back", rig.place(clamp_back(), (0, -1, 0), (1, 0, 0), (0, 0, 1),
                                            (TOP_CAM_X, POST_Y, BEAM_Z + zf))))
    out.append(("side_clamp_back", rig.place(clamp_back(), (0, 0, 1), (0, 1, 0), (-1, 0, 0),
                                             (POST_X - zf, SIDE_CAM_Y, SIDE_Z))))
    return out


def build_assembly():
    a = cq.Assembly(name="hand_rig_pla")
    pla, pla2 = cq.Color(0.20, 0.45, 0.85), cq.Color(0.95, 0.50, 0.15)
    for name, part, xd, yd, zd, org, _ in frame_parts():
        col = pla if any(k in name for k in ("post", "beam", "arm", "foot_")) and "cap" not in name else pla2
        a.add(rig.place(part, xd, yd, zd, org), name=name, color=col)
    cols = {"cradle": pla2, "tilt_clamp": pla2, "clamp_back": pla2, "standoffs": cq.Color(0.8, 0.65, 0.2),
            "camera": cq.Color(0.1, 0.35, 0.15), "lens": cq.Color(0.12, 0.12, 0.14)}
    for name, part in camera_parts():
        a.add(part, name=name, color=next(v for k, v in cols.items() if k in name))
    c, h = rig.WORKSPACE_C, rig.WORKSPACE_HALF
    a.add(cq.Workplane("XY").box(2 * h, 2 * h, 2 * h).translate(c), name="workspace_20cm",
          color=cq.Color(0.2, 0.5, 1.0, 0.15))
    return a


PRINT_LIST = [  # (file name, builder, quantity, note)
    ("segment_220", lambda: segment(220), 7, "post x2, beam x3, side arm x1, left foot x1"),
    ("segment_200", lambda: segment(200), 3, "post x1, back foot x2"),
    ("post_top_125", lambda: segment(POST_TOP, plug=False), 1, "top of the post"),
    ("base_node", base_node, 1, "foot corner under the post"),
    ("branch_clamp", branch_clamp, 2, "elbow (beam) and tee (side arm)"),
    ("clamp_back", clamp_back, 4, "back plates for all four clamps"),
    ("tilt_clamp", tilt_clamp, 2, "camera tilt bases"),
    ("camera_cradle", None, 2, "holds the camera board"),
    ("foot_cap", foot_cap, 2, "ends of the two feet"),
]
