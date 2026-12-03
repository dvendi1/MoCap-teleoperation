"""Renders for the all-PLA rig."""
import sys
import numpy as np
import vtk
import cadquery as cq
import rig
import rig_pla as rp
from coverage import camera_pose
from render import add_shape, add_lines, frustum, shoot


def poses():
    pz = rig.BASE_T + rig.PIVOT_H
    top_ax = np.column_stack([[-1, 0, 0], [0, 1, 0], [0, 0, -1]])
    side_ax = np.column_stack([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
    return {"TOP": camera_pose(np.array([rp.TOP_CAM_X, rp.POST_Y, rp.BEAM_Z - 20 - pz]), top_ax, rp.TOP_TILT),
            "SIDE": camera_pose(np.array([rp.POST_X + 20 + pz, rp.SIDE_CAM_Y, rp.SIDE_Z]), side_ax, -rp.SIDE_TILT)}


def base_renderer(white=False):
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1) if white else ren.SetBackground(0.97, 0.97, 0.98)
    ren.SetBackground2(0.86, 0.88, 0.92)
    ren.GradientBackgroundOn()
    return ren


def desk(ren, x0=-900, x1=400, y0=-450, y1=500):
    d = vtk.vtkPlaneSource()
    d.SetOrigin(x0, y0, -0.5)
    d.SetPoint1(x1, y0, -0.5)
    d.SetPoint2(x0, y1, -0.5)
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(d.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.GetProperty().SetColor(0.80, 0.72, 0.60)
    a.GetProperty().SetAmbient(0.4)
    ren.AddActor(a)


def scene(asm, frustums=True):
    ren = base_renderer()
    for ch in asm.children:
        col = ch.color.toTuple() if ch.color else (0.7, 0.7, 0.7, 1)
        add_shape(ren, ch.obj.val(), col)
    if frustums:
        for name, (c, ax) in poses().items():
            add_lines(ren, frustum(c, ax, 470 if name == "TOP" else 560), (0.1, 0.45, 0.95), 1.4, 0.55)
    desk(ren)
    return ren


def exploded_joint(path):
    """Two tube sections pulled apart, with the two set screws and their nuts."""
    ren = base_renderer(white=True)
    blue, steel = (0.20, 0.45, 0.85), (0.35, 0.36, 0.40)
    lower = rp.segment(60)                                    # plug on top: z 60..90
    z_up = 135.0
    upper = rp.segment(60).translate((0, 0, z_up))            # its socket mouth hovers above the plug
    add_shape(ren, lower.val(), blue)
    add_shape(ren, upper.val(), blue)
    c = rp.OUT / 2 + rp.PAD_T / 2
    zs = z_up + rp.SCREW_Z
    for ang in (0, 90):
        nut = (cq.Workplane("YZ", origin=(c - 1.6, 0, 0)).center(0, z_up + rp.SOCK_L + 16).polygon(6, 8.0).extrude(3.2)
               .rotate((0, 0, 0), (0, 0, 1), ang))
        scr = (cq.Workplane("YZ", origin=(rp.OUT / 2 + rp.PAD_T + 22, 0, 0)).center(0, zs).circle(3.5).extrude(4)
               .union(cq.Workplane("YZ", origin=(rp.OUT / 2 + rp.PAD_T + 10, 0, 0)).center(0, zs).circle(2).extrude(12))
               .rotate((0, 0, 0), (0, 0, 1), ang))
        add_shape(ren, nut.val(), steel)
        add_shape(ren, scr.val(), steel)
    labels = [("plug", (-10, -40, 85), 18, (0.1, 0.2, 0.5)),
              ("socket", (-30, -60, z_up + 8), 18, (0.1, 0.2, 0.5)),
              ("M4 nuts drop into these slots", (20, 75, z_up + rp.SOCK_L + 32), 15, (0.2, 0.2, 0.2)),
              ("M4 x 12 screws push the plug into\nthe far corner: no wobble", (10, 62, zs - 30), 15, (0.2, 0.2, 0.2)),
              ("socket slides down until it\nsits on this shoulder", (25, -48, 60), 14, (0.3, 0.3, 0.3))]
    shoot(ren, path, (400, 320, 320), (5, 5, 125), size=(1300, 1200), labels=labels)


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "out_pla"
    if len(sys.argv) > 2 and sys.argv[2] == "joint":
        exploded_joint(f"{out}/view_joint_exploded.png")
        sys.exit()
    asm = rp.build_assembly()
    p = poses()
    shoot(scene(asm), f"{out}/view_overview.png", (-1600, -2000, 1450), (-280, 80, 380), labels=[
        ("TOP camera", p["TOP"][0] + [60, 60, 120], 20, (0.1, 0.1, 0.1)),
        ("SIDE camera", p["SIDE"][0] + [0, -60, 110], 20, (0.1, 0.1, 0.1)),
        ("hand workspace (20 cm)", (40, -110, 310), 17, (0.1, 0.3, 0.8)),
        ("you sit here", (-50, -430, 60), 17, (0.3, 0.3, 0.3)),
        ("clamp the feet to the desk", (-560, 300, 30), 15, (0.6, 0.15, 0.1))])
    shoot(scene(asm, False), f"{out}/view_back.png", (900, 1900, 900), (-300, 100, 380))
    shoot(scene(asm, False), f"{out}/view_side_camera_closeup.png", (-330, -330, 520), (-575, 15, 350), size=(1400, 1100))
    shoot(scene(asm, False), f"{out}/view_top_camera_closeup.png", (230, -150, 590), (-40, 220, 740), size=(1400, 1100))
    shoot(scene(asm, False), f"{out}/view_base_node.png", (-350, -250, 300), (-600, 180, 60), size=(1400, 1100))
    exploded_joint(f"{out}/view_joint_exploded.png")
