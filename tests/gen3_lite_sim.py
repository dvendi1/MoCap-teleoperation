"""
gen3_lite_sim.py - a kinematic stand-in for the Kinova Gen3 Lite + MoveIt Servo + its trajectory
controller, for testing teleop_node without ROS or Gazebo.

The joint geometry is copied from kortex_description (arms/gen3_lite/6dof/urdf/gen3_lite_macro.xacro,
grippers/gen3_lite_2f: tool_frame 0.13 m past end_effector_link, turned 90 deg about z). Velocity and
acceleration limits are from kinova_gen3_lite_moveit_config/config/joint_limits.yaml.
"""
import numpy as np

JOINTS = [((0, 0, 0.12825), (0, 0, 0)), ((0, -0.03, 0.115), (1.5708, 0, 0)), ((0, 0.28, 0), (-3.1416, 0, 0)),
          ((0, -0.14, 0.02), (1.5708, 0, 0)), ((0.0285, 0, 0.105), (0, 1.5708, 0)),
          ((-0.105, 0, 0.0285), (0, -1.5708, 0))]
LOWER = np.array([-2.68, -2.61, -2.61, -2.6, -2.53, -2.6])
UPPER = -LOWER
VMAX = np.array([1.6, 1.6, 1.6, 1.6, 1.6, 3.2])
AMAX = np.array([0.86, 0.43, 0.34, 0.86, 8.6, 8.6])


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def T(xyz, R):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, xyz
    return M


TOOL = T((0, 0, 0.13), rpy(0, 0, np.pi / 2))


def fk(q):
    """Tool frame pose in base_link (4x4) and the joint frames."""
    M, frames = np.eye(4), []
    for (xyz, r), qi in zip(JOINTS, q):
        M = M @ T(xyz, rpy(*r)) @ T((0, 0, 0), rpy(0, 0, qi))
        frames.append(M.copy())
    return M @ TOOL, frames


def jacobian(q):
    M, frames = fk(q)
    p, J = M[:3, 3], np.zeros((6, 6))
    for i, F in enumerate(frames):
        z, o = F[:3, 2], F[:3, 3]
        J[:3, i], J[3:, i] = np.cross(z, p - o), z
    return J


class Arm:
    """Joint state + the two things that move it: a joint trajectory (homing) or Servo twists."""

    def __init__(self, q0=None):
        self.q = np.zeros(6) if q0 is None else np.array(q0, float)
        self.qd = np.zeros(6)
        self.traj = None              # (t_start, q_start, q_goal, duration)
        self.twist = None             # (t_received, v, w)
        self.max_cond = 0.0
        self.singularity_thresholds = (30.0, 60.0)          # servo_gen3_lite.yaml

    def start_trajectory(self, t, q_goal, duration):
        self.traj = (t, self.q.copy(), np.array(q_goal, float), duration)
        self.twist = None

    def servo_twist(self, t, v, w):
        self.twist = (t, np.asarray(v, float), np.asarray(w, float))
        self.traj = None

    def step(self, t, dt, command_timeout=0.15):
        if self.traj is not None:
            t0, qa, qb, dur = self.traj
            s = min(1.0, max(0.0, (t - t0) / dur))
            s = s * s * (3 - 2 * s)                                   # smooth start and stop
            q_new = qa + (qb - qa) * s
            self.qd, self.q = (q_new - self.q) / dt, q_new
            return
        want = np.zeros(6)
        if self.twist is not None and t - self.twist[0] <= command_timeout:
            J = jacobian(self.q)
            c = np.linalg.cond(J)
            self.max_cond = max(self.max_cond, c)
            x = np.r_[self.twist[1], self.twist[2]]
            want = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), x)     # damped least squares, like IK
            # Servo slows down between its two singularity thresholds and stops at the second
            lo, hi = self.singularity_thresholds
            want = want * float(np.clip((hi - c) / (hi - lo), 0.0, 1.0))
            scale = np.max(np.abs(want) / VMAX)
            if scale > 1:
                want = want / scale
        # acceleration-limited smoothing, as Servo's AccelerationLimitedPlugin: the whole velocity change is
        # scaled down together (keeping the direction of motion) until no joint exceeds its limit
        dv = want - self.qd
        ratio = np.max(np.abs(dv) / (AMAX * dt))
        if ratio > 1:
            dv = dv / ratio
        self.qd = self.qd + dv
        self.q = np.clip(self.q + self.qd * dt, LOWER + 0.1, UPPER - 0.1)
