"""test_teleop_math.py - checks the rotation maths and clutch used by teleop_node.   python tests/test_teleop_math.py"""
import sys

import numpy as np

from _paths import ROOT

sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "hand_teleop"))
from hand_teleop.teleop_math import (Clutch, Reference, follow_command, from_rotvec, mat_to_quat,  # noqa: E402
                                     quat_to_mat, rotvec)

rng = np.random.default_rng(1)
ok = True


def check(name, cond, detail=""):
    global ok
    ok &= bool(cond)
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))


worst = 0.0
for _ in range(2000):
    v = rng.normal(size=3)
    v *= rng.uniform(0, np.pi) / np.linalg.norm(v)
    R = from_rotvec(v)
    worst = max(worst, np.abs(quat_to_mat(mat_to_quat(R)) - R).max(), np.abs(from_rotvec(rotvec(R)) - R).max())
check("quaternion and rotation-vector round trips", worst < 1e-9, f"worst {worst:.1e}")
R180 = from_rotvec(np.array([0, 0.6, 0.8]) * np.pi)
check("180 degree rotation handled", np.abs(from_rotvec(rotvec(R180)) - R180).max() < 1e-6)

Rz = from_rotvec([0, 0, -np.pi / 2])
c = Clutch(M=Rz, box_min=[0.2, -0.2, 0.1], box_max=[0.45, 0.2, 0.35], max_reach=0.43)
R0 = from_rotvec([0.1, 0.2, 0.3])
d0 = np.array([0.02, 0.01, 0.0])
dR0 = from_rotvec([0, 0, 0.3])
c.engage([0.3, 0.0, 0.25], R0, d0, dR0)
p, R = c.target(d0, dR0)
check("no jump at engage, even when the hand isn't at its baseline", np.allclose(p, [0.3, 0, 0.25]) and np.allclose(R, R0))
p, _ = c.target(d0 + [0, 0.05, 0], dR0)
check("hand 5 cm away from you -> target 5 cm along robot +x", np.allclose(p, [0.35, 0, 0.25]))
p, _ = c.target(d0 + [0.05, 0, 0], dR0)
check("hand 5 cm to your right -> target 5 cm along robot -y", np.allclose(p, [0.3, -0.05, 0.25]))
_, R = c.target(d0, from_rotvec([0, 0, 0.5]) @ dR0)
check("hand turns 0.5 rad about vertical -> target turns 0.5 rad about vertical", np.allclose(rotvec(R @ R0.T), [0, 0, 0.5]))
p, _ = c.target(d0 + [0, 1.0, 0], dR0)
check("target kept inside the box and reach", p[0] <= 0.45 + 1e-9 and np.hypot(p[0], p[1]) <= 0.43 + 1e-9, str(np.round(p, 3)))

ref = Reference(3.0, 3.0, 0.15, 0.8, 0.05, 0.25)
ref.reset([0.3, 0, 0.25], np.eye(3))
peak_v, peak_a, prev_v, xs = 0, 0, np.zeros(3), []
for _ in range(1000):                                   # 10 s toward a target 10 cm away
    p, R, v, w = ref.step([0.4, 0, 0.25], np.eye(3), 0.01)
    peak_v, peak_a = max(peak_v, np.linalg.norm(v)), max(peak_a, np.linalg.norm(v - prev_v) / 0.01)
    prev_v = v
    xs.append(p[0])
check("reference reaches the target without overshoot", abs(xs[-1] - 0.4) < 1e-3 and max(xs) <= 0.4 + 1e-4,
      f"end {xs[-1]:.4f}, max {max(xs):.4f}")
check("reference respects speed and acceleration limits", peak_v <= 0.15 + 1e-9 and peak_a <= 0.05 + 1e-6,
      f"peak {peak_v:.3f} m/s, {peak_a:.3f} m/s^2")
v, w = follow_command([0.3, 0, 0.25], np.eye(3), [0.31, 0, 0.25], np.eye(3), [0.02, 0, 0], [0, 0, 0], 3.0, 0.15, 0.8)
check("follow command = reference velocity + correction", np.allclose(v, [0.05, 0, 0]) and np.allclose(w, 0))
print("\nALL PASSED" if ok else "\nSOME CHECKS FAILED")
sys.exit(0 if ok else 1)
