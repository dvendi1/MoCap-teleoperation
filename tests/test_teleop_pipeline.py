"""
test_teleop_pipeline.py - the ROS side of the pipeline, end to end, without ROS:

  fake_hand messages -> hand_pose_bridge -> teleop_node -> (stand-in MoveIt Servo) -> simulated Gen3 Lite
                                         -> gripper_node -> (gripper action goals)

The real node code runs on a fake rclpy (tests/rosfake.py); the arm is a kinematic Gen3 Lite model
(tests/gen3_lite_sim.py). Settings come from ros2_ws/src/hand_teleop_bringup/config/teleop.yaml.

    python tests/test_teleop_pipeline.py
"""
import sys

import numpy as np
import yaml

from _paths import ROOT

sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "hand_teleop"))
import rosfake  # noqa: E402

rosfake.install()
rosfake.WORLD_PRINT_LOGS = "-v" in sys.argv
LAP = float(next((a.split("=")[1] for a in sys.argv if a.startswith("--lap=")), "8"))
from hand_teleop import fake_hand, hand_pose_bridge, teleop_node, gripper_node  # noqa: E402
fake_hand.LAP_S = LAP
from hand_teleop.teleop_math import mat_to_quat, rotvec  # noqa: E402
import gen3_lite_sim as sim  # noqa: E402

W = rosfake.WORLD
cfg = yaml.safe_load((ROOT / "ros2_ws/src/hand_teleop_bringup/config/teleop.yaml").read_text())
rosfake.PARAMS.update({name: dict(v["ros__parameters"]) for name, v in cfg.items()})
rosfake.PARAMS["hand_pose_bridge"]["port"] = 0                 # any free UDP port; the test feeds it directly

RIG_YAW = -np.pi / 2                                            # the launch file's default rig_yaw
R_RIG = sim.rpy(0, 0, RIG_YAW)
HAND_START = 7.0                                                # fake hand starts after homing + Servo setup
arm = sim.Arm()                                                 # starts straight up, like Gazebo


def tf_lookup(parent, child):
    if (parent, child) == ("base_link", "tool_frame"):
        M, _ = sim.fk(arm.q)
        return tuple(M[:3, 3]), tuple(mat_to_quat(M[:3, :3]))
    if (parent, child) == ("base_link", "hand_rig"):
        return (0.35, 0.0, 0.0), tuple(mat_to_quat(R_RIG))
    return None


W.tf_lookup = tf_lookup
# stand-in MoveIt Servo and controllers
W.services["/servo_node/switch_command_type"] = lambda r: rosfake.ServoCommandType.Response(success=r.command_type == 1)
W.services["/servo_node/pause_servo"] = lambda r: rosfake.SetBool.Response(success=True)
W.action_servers.add("/gen3_lite_2f_gripper_controller/gripper_cmd")
twists = []


def on_twist(m):
    v = np.array([m.twist.linear.x, m.twist.linear.y, m.twist.linear.z])
    w = np.array([m.twist.angular.x, m.twist.angular.y, m.twist.angular.z])
    twists.append((W.t_ns * 1e-9, m.header.frame_id, v, w))
    arm.servo_twist(W.t_ns * 1e-9, v, w)


JTC_ACTIVE_AT = 2.0          # like the real controller: commands before it is switched on are dropped


def on_traj(m):
    if W.t_ns * 1e-9 < JTC_ACTIVE_AT:
        return
    pt = m.points[-1]
    arm.start_trajectory(W.t_ns * 1e-9, pt.positions, pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9)


W.subs.setdefault("/servo_node/delta_twist_cmds", []).append(on_twist)
W.subs.setdefault("/joint_trajectory_controller/joint_trajectory", []).append(on_traj)

bridge = hand_pose_bridge.HandPoseBridge()
teleop = teleop_node.TeleopNode()
REF = []                                                        # (t, reference position) as teleop_node steps it
_ref_step = teleop.reference.step


def _record_ref(p_t, R_t, dt):
    out = _ref_step(p_t, R_t, dt)
    REF.append((W.t_ns * 1e-9, out[0].copy()))
    return out


teleop.reference.step = _record_ref
gripper = gripper_node.GripperNode()

log = []                                                        # (t, tool position, tool rotation, active)


class Driver(rosfake.Node):
    """Steps the simulated arm, publishes joint states, and plays the fake hand into the bridge."""

    def __init__(self):
        super().__init__("test_driver")
        self.create_timer(0.005, self.physics)
        self.create_timer(0.01, self.joint_states)
        self.create_timer(1 / 60, self.hand)
        self.active = False
        self.create_subscription(None, "/teleop/active", lambda m: setattr(self, "active", m.data), 1)

    def physics(self):
        t = W.t_ns * 1e-9
        arm.step(t, 0.005)
        M, _ = sim.fk(arm.q)
        log.append((t, M[:3, 3].copy(), M[:3, :3].copy(), self.active))

    def joint_states(self):
        W.publish("/joint_states", rosfake.JointState(name=[f"joint_{i}" for i in range(1, 7)], position=list(arm.q)))

    def hand(self):
        t = W.t_ns * 1e-9
        if t < HAND_START:
            return
        m, _ = fake_hand.message(t - HAND_START)
        bridge.last_rx = W.now()
        bridge.publish(m)


Driver()
LOST_AT = HAND_START + 1.0 + fake_hand.LAPS * LAP           # when the fake hand is 'lost'
W.run_until(LOST_AT + 1.0 + LAP)

# ------------------------------------------------------------------------------ checks
ts = np.array([r[0] for r in log])
P = np.array([r[1] for r in log])
active = np.array([r[3] for r in log])
ok = True


def check(name, cond, detail=""):
    global ok
    ok &= bool(cond)
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))


def at(t):
    return int(np.searchsorted(ts, t))


print(f"\nPipeline: fake hand ({LAP:.0f} s per lap) -> bridge -> teleop_node -> Servo stand-in -> Gen3 Lite model")
q_home = np.array(rosfake.PARAMS["teleop_node"]["home_positions"])
lines = [l[2] for l in teleop.get_logger().lines]
sends = sum("Moving to the home pose" in l for l in lines)
first_on = next(t for t, *_, a in log if a)                    # first moment the arm follows the hand
check("homing resent when the controller ignored it; at home before following the hand",
      sends >= 2 and any("didn't respond" in l for l in lines) and np.allclose(P[at(first_on)], sim.fk(q_home)[0][:3, 3], atol=0.003),
      f"{sends} home commands, tool at {np.round(P[at(first_on)], 3)} m when following starts at {first_on:.2f} s")
check("Servo switched to twist mode", any("Servo is in twist mode" in l for l in lines))
frames = {f for _, f, _, _ in twists}
check("twists are in base_link", frames == {"base_link"}, str(frames))

# engagement windows from /teleop/active
edges = np.flatnonzero(np.diff(active.astype(int)))
on_times = ts[edges[active[edges + 1]]] if len(edges) else []
off_times = ts[edges[~active[edges + 1]]] if len(edges) else []
check("engages after the 1 s hold", len(on_times) >= 1 and abs(on_times[0] - (HAND_START + 1.0)) < 0.1,
      f"engaged at {np.round(on_times, 2)} s")
check("disengages when the hand is lost, re-engages when it's back",
      len(off_times) >= 1 and len(on_times) >= 2 and abs(off_times[0] - LOST_AT) < 0.4,
      f"off at {np.round(off_times, 2)} s")

# no jump at engage: speed right after (re-)engaging stays small
speed = np.linalg.norm(np.diff(P, axis=0), axis=1) / 0.005
for i, t_on in enumerate(on_times[:2]):
    k = at(t_on)
    check(f"no jump when engaging #{i + 1}", speed[k:k + 20].max() < 0.05, f"max speed {speed[k:k + 20].max():.3f} m/s")

# the arm follows the reference teleop_node gives it (what we control directly)
rt = np.array([r[0] for r in REF])
ref_err = np.array([np.linalg.norm(P[at(t + 0.005)] - p) for t, p in REF[::10]])
check("arm follows teleop's reference", np.median(ref_err) < 0.005 and ref_err.max() < 0.02,
      f"median {np.median(ref_err) * 1000:.1f} mm, worst {ref_err.max() * 1000:.1f} mm")

# and the reference follows the hand: compare the tool's movement with the hand's, mapped through the rig
e0 = at(on_times[0]) + 1
p_eng = P[e0]
errs = []
for t in np.arange(on_times[0] + 1.0, LOST_AT - 0.1, 0.05):
    msg, _ = fake_hand.message(t - HAND_START)
    errs.append(np.linalg.norm(P[at(t)] - (p_eng + R_RIG @ np.array(msg["pos"]))))
errs = np.array(errs)
detail = f"median error {np.median(errs) * 1000:.1f} mm, worst {errs.max() * 1000:.1f} mm"
FAST = LAP < 8           # faster than the arm can accelerate: it should stay stable, not keep up
if FAST:
    print(f"  [INFO] tool vs hand at {LAP:.0f} s per lap (too fast for this arm, so it lags): {detail}")
else:
    check(f"tool follows the hand (5 cm circle, {LAP:.0f} s per lap)", np.median(errs) < 0.02 and errs.max() < 0.04, detail)
# direction: half a lap in, the hand is 10 cm AWAY from the user -> robot +x
t_far = HAND_START + 1.0 + LAP / 2 + 0.5
moved = P[at(t_far)] - p_eng
if not FAST:
    check("hand moved away from you -> gripper moved forward (+x)", moved[0] > 0.07 and abs(moved[1]) < 0.04,
          f"gripper moved {np.round(moved * 1000).astype(int)} mm")
# rotation: a quarter lap in, the hand has turned +TURN_DEG about vertical
t_q = HAND_START + 1.0 + LAP / 4 + 0.5
rv = np.degrees(rotvec(log[at(t_q)][2] @ log[e0][2].T))
check("hand turned about vertical -> gripper turned about vertical",
      rv[2] > 0.6 * fake_hand.TURN_DEG and abs(rv[0]) < 5 and abs(rv[1]) < 5, f"turned {np.round(rv, 1)} deg")
inside = np.all((P >= np.array(rosfake.PARAMS["teleop_node"]["workspace_min"]) - 0.01) &
                (P <= np.array(rosfake.PARAMS["teleop_node"]["workspace_max"]) + 0.01), axis=1)[e0:]
check("tool stays inside the workspace box", inside.all())
check("never reaches Servo's singularity stop (60)", arm.max_cond < 50, f"worst condition number {arm.max_cond:.1f}")
lost = [t for t, _, v, w in twists if LOST_AT + 0.3 < t < LOST_AT + 0.9 and (np.any(v) or np.any(w))]
check("no motion commands while the hand is lost", not lost)

goals = rosfake.WORLD.action_goals.get("/gen3_lite_2f_gripper_controller/gripper_cmd", [])
gpos = np.array([g.command.position for _, g in goals])
gt = np.array([t for t, _ in goals])
rate = len(goals) / (W.t_ns * 1e-9 - HAND_START - 2.0)
check("gripper follows the finger gap", len(goals) > 10 and gpos.min() < 0.2 and gpos.max() > 0.6 and
      gpos.min() >= 0 and gpos.max() <= 0.8, f"{len(goals)} goals, positions {gpos.min():.2f}..{gpos.max():.2f}")
check("gripper goals are rate-limited", np.min(np.diff(gt)) >= 0.149 and rate < 7, f"{rate:.1f} goals/s on average")
check("no gripper goals while not engaged", not any(LOST_AT + 0.05 < t < LOST_AT + 0.9 for t in gt))
print("\nALL PASSED" if ok else "\nSOME CHECKS FAILED")
sys.exit(0 if ok else 1)
