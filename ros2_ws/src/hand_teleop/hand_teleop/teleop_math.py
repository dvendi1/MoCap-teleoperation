"""
teleop_math.py - the maths behind teleop_node, kept free of ROS so it can be tested on its own.

Conventions: rotation matrices are 3x3 numpy arrays, quaternions are (x, y, z, w) like ROS.
"Rotation since the baseline" from the hand is a rig-frame (left-multiplied) rotation: R_now = dR @ R_base.
"""
import numpy as np


def quat_to_mat(q):
    x, y, z, w = (float(v) for v in q)
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def mat_to_quat(R):
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s]
    q = np.array(q) / np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def rotvec(R):
    """Rotation matrix -> rotation vector (axis * angle, radians)."""
    c = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    angle = np.arccos(c)
    if angle < 1e-9:
        return np.zeros(3)
    if angle > np.pi - 1e-6:                          # 180 deg: axis from the diagonal
        axis = np.sqrt(np.maximum((np.diag(R) + 1) / 2, 0))
        i = int(np.argmax(axis))
        axis[(i + 1) % 3] = np.copysign(axis[(i + 1) % 3], R[i, (i + 1) % 3])
        axis[(i + 2) % 3] = np.copysign(axis[(i + 2) % 3], R[i, (i + 2) % 3])
        return axis / np.linalg.norm(axis) * angle
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * np.sin(angle))
    return axis * angle


def from_rotvec(v):
    angle = np.linalg.norm(v)
    if angle < 1e-12:
        return np.eye(3)
    k = v / angle
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


def clamp_norm(v, max_norm):
    n = np.linalg.norm(v)
    return v * (max_norm / n) if n > max_norm > 0 else v


class Clutch:
    """Turns "how far the hand has moved since its baseline" into a target pose for the gripper.

    engage() remembers where the gripper and the hand are at that moment, so engaging (or
    re-engaging after the hand was lost) never makes the arm jump: the target starts exactly
    where the gripper already is, and then follows the hand's motion from there.

    M is the rotation from the rig frame to the robot's base frame (the rig's axes, written in
    base-frame coordinates), so a hand movement d becomes M @ d for the robot.
    """

    def __init__(self, M=np.eye(3), scale=1.0, rotation_scale=1.0, follow_rotation=True,
                 box_min=None, box_max=None, max_reach=None):
        self.M = np.asarray(M, float)
        self.scale, self.rotation_scale, self.follow_rotation = scale, rotation_scale, follow_rotation
        self.box_min = None if box_min is None else np.asarray(box_min, float)
        self.box_max = None if box_max is None else np.asarray(box_max, float)
        self.max_reach = max_reach              # horizontal distance from the base's vertical axis
        self.p0 = self.R0 = self.d0 = self.dR0 = None

    @property
    def engaged(self):
        return self.p0 is not None

    def engage(self, p_ee, R_ee, d_pos, d_R):
        self.p0, self.R0 = np.asarray(p_ee, float), np.asarray(R_ee, float)
        self.d0, self.dR0 = np.asarray(d_pos, float), np.asarray(d_R, float)

    def release(self):
        self.p0 = self.R0 = self.d0 = self.dR0 = None

    def clamp(self, p):
        if self.box_min is not None:
            p = np.maximum(p, self.box_min)
        if self.box_max is not None:
            p = np.minimum(p, self.box_max)
        if self.max_reach:
            r = np.hypot(p[0], p[1])
            if r > self.max_reach:
                p = np.array([p[0] * self.max_reach / r, p[1] * self.max_reach / r, p[2]])
        return p

    def target(self, d_pos, d_R):
        """Target gripper position and orientation (base frame) for the hand's current delta."""
        dp = self.M @ (np.asarray(d_pos, float) - self.d0) * self.scale
        p_t = self.clamp(self.p0 + dp)
        if not self.follow_rotation:
            return p_t, self.R0
        dR_rig = np.asarray(d_R, float) @ self.dR0.T              # hand rotation since engaging
        dR_base = self.M @ dR_rig @ self.M.T                       # the same rotation, in robot axes
        if self.rotation_scale != 1.0:
            dR_base = from_rotvec(rotvec(dR_base) * self.rotation_scale)
        return p_t, dR_base @ self.R0


def approach_speed(error, kp, max_speed, max_accel):
    """Speed toward a target `error` away: proportional (kp * error) close in, never faster than
    max_speed, and never faster than it could brake from in the remaining distance
    (sqrt(2 * a * error), using 90% of a for margin), so it arrives without overshooting."""
    s = min(kp * error, max_speed)
    if max_accel > 0:
        s = min(s, np.sqrt(2 * 0.9 * max_accel * error))
    return s


def rate_limit(prev, new, max_change):
    """Move from prev toward new by at most max_change (vector norm)."""
    return np.asarray(prev, float) + clamp_norm(np.asarray(new, float) - np.asarray(prev, float), max_change)


class Reference:
    """A smoothed copy of the target that only moves the way the arm can: limited speed, limited
    acceleration, and braking in time so it never overshoots. The arm is then asked to follow this
    reference (its velocity is the feed-forward), which it can actually do, instead of chasing the raw
    target and overshooting when the hand changes direction faster than the arm can.

    Position and orientation are handled the same way (orientation as a rotation vector)."""

    def __init__(self, kp_linear, kp_angular, max_linear, max_angular, max_linear_accel, max_angular_accel):
        self.kp = (kp_linear, kp_angular)
        self.vmax = (max_linear, max_angular)
        self.amax = (max_linear_accel, max_angular_accel)
        self.p = self.R = None
        self.v, self.w = np.zeros(3), np.zeros(3)

    def reset(self, p, R):
        self.p, self.R = np.asarray(p, float).copy(), np.asarray(R, float).copy()
        self.v, self.w = np.zeros(3), np.zeros(3)

    @staticmethod
    def _toward(err, vel, kp, vmax, amax, dt):
        d = np.linalg.norm(err)
        want = np.zeros(3) if d < 1e-6 else err / d * approach_speed(d, kp, vmax, amax)
        return rate_limit(vel, want, amax * dt)

    def step(self, p_t, R_t, dt):
        """Advance one time step toward the target. Returns (position, rotation, linear vel, angular vel)."""
        self.v = self._toward(np.asarray(p_t, float) - self.p, self.v, self.kp[0], self.vmax[0], self.amax[0], dt)
        self.p = self.p + self.v * dt
        self.w = self._toward(rotvec(np.asarray(R_t, float) @ self.R.T), self.w, self.kp[1], self.vmax[1], self.amax[1], dt)
        self.R = from_rotvec(self.w * dt) @ self.R
        return self.p, self.R, self.v, self.w


def follow_command(p_cur, R_cur, p_ref, R_ref, v_ref, w_ref, k_track, max_linear, max_angular):
    """Velocity for the arm: the reference's own velocity plus a small correction toward it."""
    v = np.asarray(v_ref, float) + k_track * (np.asarray(p_ref, float) - np.asarray(p_cur, float))
    w = np.asarray(w_ref, float) + k_track * rotvec(np.asarray(R_ref, float) @ np.asarray(R_cur, float).T)
    return clamp_norm(v, max_linear), clamp_norm(w, max_angular)
