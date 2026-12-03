"""Render the rig assembly with VTK (offscreen) to PNG images."""
import sys
import numpy as np
import vtk
import cadquery as cq
import rig
from coverage import camera_pose, F, W as IMG_W, H as IMG_H


def polydata(shape, tol=0.2):
    verts, tris = shape.tessellate(tol, 0.3)
    pts = vtk.vtkPoints()
    for v in verts:
        pts.InsertNextPoint(v.x, v.y, v.z)
    cells = vtk.vtkCellArray()
    for t in tris:
        cells.InsertNextCell(3, t)
    pd = vtk.vtkPolyData()
    pd.SetPoints(pts)
    pd.SetPolys(cells)
    n = vtk.vtkPolyDataNormals()
    n.SetInputData(pd)
    n.SetFeatureAngle(35)
    n.Update()
    return n.GetOutput()


def add_shape(ren, shape, rgba, edges=False):
    m = vtk.vtkPolyDataMapper()
    m.SetInputData(polydata(shape))
    a = vtk.vtkActor()
    a.SetMapper(m)
    p = a.GetProperty()
    p.SetColor(*rgba[:3])
    p.SetOpacity(rgba[3] if len(rgba) > 3 else 1.0)
    p.SetAmbient(0.25)
    p.SetDiffuse(0.8)
    p.SetSpecular(0.15)
    if edges:
        p.EdgeVisibilityOn()
        p.SetEdgeColor(0.3, 0.3, 0.3)
    ren.AddActor(a)
    return a


def add_lines(ren, segments, rgb, width=2.0, opacity=1.0):
    pts, lines = vtk.vtkPoints(), vtk.vtkCellArray()
    for p0, p1 in segments:
        i = pts.InsertNextPoint(*p0)
        j = pts.InsertNextPoint(*p1)
        lines.InsertNextCell(2)
        lines.InsertCellPoint(i)
        lines.InsertCellPoint(j)
    pd = vtk.vtkPolyData()
    pd.SetPoints(pts)
    pd.SetLines(lines)
    m = vtk.vtkPolyDataMapper()
    m.SetInputData(pd)
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.GetProperty().SetColor(*rgb)
    a.GetProperty().SetLineWidth(width)
    a.GetProperty().SetOpacity(opacity)
    ren.AddActor(a)


def add_label(ren, text, pos, size=22, rgb=(0.1, 0.1, 0.1)):
    t = vtk.vtkBillboardTextActor3D()
    t.SetInput(text)
    t.SetPosition(*pos)
    tp = t.GetTextProperty()
    tp.SetFontSize(size)
    tp.SetColor(*rgb)
    tp.SetBold(True)
    tp.SetBackgroundColor(1, 1, 1)
    tp.SetBackgroundOpacity(0.75)
    tp.SetJustificationToCentered()
    ren.AddActor(t)


def frustum(centre, axes, depth):
    """Camera view pyramid lines out to a given depth (mm)."""
    corners = []
    for u, v in ((0, 0), (IMG_W, 0), (IMG_W, IMG_H), (0, IMG_H)):
        d = np.array([(u - IMG_W / 2) / F, (v - IMG_H / 2) / F, 1.0])
        corners.append(centre + depth * (axes.T @ d))
    segs = [(centre, c) for c in corners]
    segs += [(corners[i], corners[(i + 1) % 4]) for i in range(4)]
    return segs


def camera_poses():
    zf = rig.EXT / 2
    pz = rig.BASE_T + rig.PIVOT_H
    top_axes = np.column_stack([[-1, 0, 0], [0, 1, 0], [0, 0, -1]])
    top_piv = np.array([0, rig.TOP_MOUNT_Y, rig.CROSSBAR_Z - pz])
    side_axes = np.column_stack([[0, 1, 0], [0, 0, 1], [1, 0, 0]])
    side_piv = np.array([rig.LEFT_X + zf + pz, 0, rig.SIDE_MOUNT_Z])
    return {"TOP": camera_pose(top_piv, top_axes, rig.TOP_TILT),
            "SIDE": camera_pose(side_piv, side_axes, rig.SIDE_TILT)}


def scene(assembly, show_frustums=True, labels=True, hide=()):
    ren = vtk.vtkRenderer()
    ren.SetBackground(0.97, 0.97, 0.98)
    ren.SetBackground2(0.86, 0.88, 0.92)
    ren.GradientBackgroundOn()
    for ch in assembly.children:
        if any(h in ch.name for h in hide):
            continue
        col = ch.color.toTuple() if ch.color else (0.7, 0.7, 0.7, 1)
        add_shape(ren, ch.obj.val(), col)
    if show_frustums:
        for name, (c, ax) in camera_poses().items():
            add_lines(ren, frustum(c, ax, 470 if name == "TOP" else 560), (0.1, 0.45, 0.95), 1.4, 0.55)
    # desk
    desk = vtk.vtkPlaneSource()
    desk.SetOrigin(-800, -450, -0.5)
    desk.SetPoint1(500, -450, -0.5)
    desk.SetPoint2(-800, 450, -0.5)
    dm = vtk.vtkPolyDataMapper()
    dm.SetInputConnection(desk.GetOutputPort())
    da = vtk.vtkActor()
    da.SetMapper(dm)
    da.GetProperty().SetColor(0.80, 0.72, 0.60)
    da.GetProperty().SetAmbient(0.4)
    ren.AddActor(da)
    return ren


def shoot(ren, path, pos, focal, up=(0, 0, 1), size=(1600, 1100), parallel=None, zoom=1.0, labels=()):
    lk = vtk.vtkLightKit()
    lk.AddLightsToRenderer(ren)
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetSize(*size)
    win.SetMultiSamples(8)
    win.AddRenderer(ren)
    cam = ren.GetActiveCamera()
    cam.SetPosition(*pos)
    cam.SetFocalPoint(*focal)
    cam.SetViewUp(*up)
    if parallel:
        cam.ParallelProjectionOn()
        cam.SetParallelScale(parallel)
    else:
        cam.ParallelProjectionOff()
        cam.SetViewAngle(30)
    ren.ResetCameraClippingRange()
    cam.Zoom(zoom)
    ren.ResetCameraClippingRange()
    win.Render()
    for text, wpos, fs, rgb in labels:
        c = vtk.vtkCoordinate()
        c.SetCoordinateSystemToWorld()
        c.SetValue(*wpos)
        x, y = c.GetComputedDisplayValue(ren)
        t = vtk.vtkTextActor()
        t.SetInput(text)
        t.SetDisplayPosition(int(x), int(y))
        tp = t.GetTextProperty()
        tp.SetFontSize(fs)
        tp.SetColor(*rgb)
        tp.SetBold(True)
        tp.SetFrame(False)
        tp.SetBackgroundColor(1, 1, 1)
        tp.SetBackgroundOpacity(0.8)
        tp.SetJustificationToCentered()
        tp.SetVerticalJustificationToCentered()
        ren.AddActor2D(t)
    win.Render()
    f = vtk.vtkWindowToImageFilter()
    f.SetInput(win)
    f.SetScale(1)
    f.Update()
    w = vtk.vtkPNGWriter()
    w.SetFileName(path)
    w.SetInputConnection(f.GetOutputPort())
    w.Write()
    win.Finalize()


def exploded_mount(path):
    """Exploded view of one camera mount with its hardware (cradle frame, pivot at origin)."""
    pz = rig.BASE_T + rig.PIVOT_H
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    ren.SetBackground2(0.90, 0.92, 0.95)
    ren.GradientBackgroundOn()
    orange, alu, steel, brass = (0.95, 0.5, 0.15), (0.75, 0.77, 0.8), (0.35, 0.36, 0.40), (0.85, 0.68, 0.25)
    gap = 40.0
    add_shape(ren, rig.tilt_base().translate((0, 0, -pz - gap)).val(), orange)
    add_shape(ren, rig.camera_cradle().val(), orange)
    ext = rig.extrusion(140).rotate((0, 0, 0), (1, 0, 0), -90).translate((0, -70, -pz - gap - 30 - 10))
    add_shape(ren, ext.val(), alu)
    so, board, lens = rig.camera_board()
    lift = 30.0
    for p, col in ((so, brass), (board, (0.1, 0.35, 0.15)), (lens, (0.12, 0.12, 0.14))):
        add_shape(ren, p.translate((0, 0, lift)).val(), col)
    nuts = (cq.Workplane("XY", origin=(0, 0, rig.PLATE_D - 14)).pushPoints(
        [(rig.BOARD_CX + sx * 17, sy * 17) for sx in (-1, 1) for sy in (-1, 1)]).polygon(6, 5.8).extrude(2))
    add_shape(ren, nuts.val(), steel)

    def bolt_x(z, x_head, length=30):
        b = (cq.Workplane("YZ", origin=(x_head, 0, 0)).center(0, z).circle(4.25).extrude(5)
             .union(cq.Workplane("YZ", origin=(x_head + 5, 0, 0)).center(0, z).circle(2.5).extrude(length)))
        add_shape(ren, b.val(), steel)
        nut = cq.Workplane("YZ", origin=(28, 0, 0)).center(0, z).polygon(6, 9.2).extrude(5)
        add_shape(ren, nut.val(), steel)
    bolt_x(-gap, -75)
    bolt_x(-gap - rig.LOCK_R, -75)
    for y in (18, -18):
        sc = (cq.Workplane("XY", origin=(0, y, -gap - pz + 6 + 22)).circle(4.75).extrude(3)
              .union(cq.Workplane("XY", origin=(0, y, -gap - pz + 6 + 12)).circle(2.5).extrude(10)))
        add_shape(ren, sc.val(), steel)
        tn = cq.Workplane("XY").box(6, 10, 4).translate((0, y, -gap - pz - 17))
        add_shape(ren, tn.val(), steel)
    labels = [
        ("camera_cradle (print)", (55, 30, 0), 17, (0.6, 0.25, 0.0)),
        ("tilt_base (print)", (0, 45, -gap - 15), 17, (0.6, 0.25, 0.0)),
        ("Arducam board", (rig.BOARD_CX, 40, 20 + lift + 18), 16, (0.1, 0.3, 0.1)),
        ("M2.5 x 10 brass standoffs\n(M2.5 nuts go behind the plate)", (rig.BOARD_CX - 30, -60, 24 + lift + 2), 14, (0.4, 0.3, 0.0)),
        ("M5 x 30 pivot bolt", (-75, 0, -gap + 14), 14, (0.2, 0.2, 0.2)),
        ("M5 x 30 lock bolt\n(runs in the curved slot)", (-75, 0, -gap - rig.LOCK_R - 18), 14, (0.2, 0.2, 0.2)),
        ("M5 nylock nuts", (36, 0, -gap - 30), 14, (0.2, 0.2, 0.2)),
        ("M5 x 10 screws + T-nuts", (0, -42, -gap - pz - 5), 14, (0.2, 0.2, 0.2)),
        ("2020 extrusion", (0, -95, -gap - pz - 40), 14, (0.3, 0.3, 0.35)),
    ]
    shoot(ren, path, (330, -330, 150), (-5, 0, -25), size=(1500, 1300), labels=labels)


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "out"
    if len(sys.argv) > 2 and sys.argv[2] == "exploded":
        exploded_mount(f"{out}/view_mount_exploded.png")
        sys.exit()
    a = rig.build_assembly()
    cams = camera_poses()
    ren = scene(a)
    shoot(ren, f"{out}/view_overview.png", (-1500, -2100, 1500), (-150, 50, 380), labels=[
        ("TOP camera", cams["TOP"][0] + [0, 90, 100], 20, (0.1, 0.1, 0.1)),
        ("SIDE camera", cams["SIDE"][0] + [0, -40, 110], 20, (0.1, 0.1, 0.1)),
        ("hand workspace (20 cm)", (0, -100, 310), 17, (0.1, 0.3, 0.8)),
        ("you sit here", (-100, -480, 120), 17, (0.3, 0.3, 0.3))])
    ren = scene(a, show_frustums=False)
    shoot(ren, f"{out}/view_side_mount_closeup.png", (-330, -330, 520), (-570, 15, 360), size=(1400, 1100))
    ren = scene(a, show_frustums=False)
    shoot(ren, f"{out}/view_top_mount_closeup.png", (180, -120, 560), (-20, 220, 700), size=(1400, 1100))
    exploded_mount(f"{out}/view_mount_exploded.png")
