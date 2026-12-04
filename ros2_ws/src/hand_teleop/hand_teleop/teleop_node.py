#!/usr/bin/env python3
"""
teleop_node - makes the Kinova gripper follow your hand, through MoveIt Servo.

    ros2 run hand_teleop teleop        (normally started by: ros2 launch hand_teleop_bringup sim.launch.py)

What it does
  1. At start-up it moves the arm to a home pose (straight up is a singularity, where Servo can't move),
     then switches MoveIt Servo to velocity ("twist") commands.
  2. While /hand/engaged is True it acts like a clutch: at the moment you engage it remembers where the
     gripper is, and from then on the target is that pose plus your hand's movement (scaled, and turned
     into the robot's axes using the TF frame hand_rig).
  3. 100 times a second it moves a smoothed "reference" toward that target, limited to speeds and
     accelerations the arm can really do (so it never overshoots), and sends Servo the velocity that
     follows the reference. The target is kept inside a workspace box.
  4. When engagement drops (hand lost, re-zeroing, messages stop) it stops sending; Servo halts the arm.

Topics
  in   /hand/engaged (std_msgs/Bool), /hand/pose_delta (geometry_msgs/PoseStamped), /joint_states
  out  /servo_node/delta_twist_cmds (geometry_msgs/TwistStamped)     velocity commands for Servo
       /teleop/target (geometry_msgs/PoseStamped)                    where the gripper is being driven (RViz)
       /teleop/active (std_msgs/Bool)                                True while the arm follows the hand
       /joint_trajectory_controller/joint_trajectory                 only for the move to the home pose
Services
  ~/go_home (std_srvs/Trigger)   stop following and move back to the home pose
All settings are parameters (see config/teleop.yaml in hand_teleop_bringup).
"""
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time

from builtin_interfaces.msg import Duration as DurationMsg
from geometry_msgs.msg import PoseStamped, TwistStamped
from moveit_msgs.msg import ServoStatus
from moveit_msgs.srv import ServoCommandType
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from hand_teleop.teleop_math import Clutch, Reference, follow_command, quat_to_mat, mat_to_quat

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class TeleopNode(Node):
    def __init__(self):
        super().__init__("teleop_node")
        p = self.declare_parameter
        self.planning_frame = p("planning_frame", "base_link").value
        self.ee_frame = p("ee_frame", "tool_frame").value
        self.rig_frame = p("rig_frame", "hand_rig").value
        servo = p("servo_node", "/servo_node").value.rstrip("/")
        self.joint_names = list(p("joint_names", [f"joint_{i}" for i in range(1, 7)]).value)
        self.home = [float(v) for v in p("home_positions", [0.0, 0.0, 1.5708, -1.5708, -1.309, 0.0]).value]
        self.home_on_start = bool(p("home_on_start", True).value)
        self.home_duration = float(p("home_duration_s", 5.0).value)
        self.v_max = float(p("max_linear_speed", 0.15).value)
        self.w_max = float(p("max_angular_speed", 0.8).value)
        self.reference = Reference(float(p("kp_linear", 3.0).value), float(p("kp_angular", 3.0).value),
                                   self.v_max, self.w_max,
                                   float(p("max_linear_accel", 0.05).value), float(p("max_angular_accel", 0.25).value))
        self.k_track = float(p("tracking_gain", 3.0).value)
        self.hand_timeout = float(p("hand_timeout_s", 0.3).value)
        rate = float(p("rate_hz", 100.0).value)
        self.dt = 1.0 / rate
        self.clutch = Clutch(scale=float(p("scale", 1.0).value),
                             rotation_scale=float(p("rotation_scale", 1.0).value),
                             follow_rotation=bool(p("follow_rotation", True).value),
                             box_min=list(p("workspace_min", [0.20, -0.20, 0.10]).value),
                             box_max=list(p("workspace_max", [0.45, 0.20, 0.35]).value),
                             max_reach=float(p("max_reach", 0.43).value))

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(Bool, "hand/engaged", self.on_engaged, 10)
        self.create_subscription(PoseStamped, "hand/pose_delta", self.on_delta, 10)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)
        self.create_subscription(ServoStatus, servo + "/status", self.on_servo_status, 10)
        self.pub_twist = self.create_publisher(TwistStamped, servo + "/delta_twist_cmds", 10)
        self.pub_target = self.create_publisher(PoseStamped, "teleop/target", 10)
        self.pub_active = self.create_publisher(Bool, "teleop/active", LATCHED)
        self.pub_traj = self.create_publisher(
            JointTrajectory, p("arm_trajectory_topic", "/joint_trajectory_controller/joint_trajectory").value, 10)
        self.cli_type = self.create_client(ServoCommandType, servo + "/switch_command_type")
        self.cli_pause = self.create_client(SetBool, servo + "/pause_servo")
        self.create_service(Trigger, "~/go_home", self.on_go_home)

        self.hand_engaged = False
        self.delta = None                    # (position, rotation matrix) since the hand's baseline
        self.delta_time = None
        self.joints = None
        self.state = "homing" if self.home_on_start else "servo_setup"
        self.home_until = self.home_sent = self.home_q0 = None
        self.servo_requests = None
        self.last_status = None
        self.last_target_pub = self.now()
        self.last_wait_log = self.now()
        self.set_active(False)
        self.create_timer(1.0 / rate, self.loop)
        self.get_logger().info(
            f"Teleop ready to start: moving '{self.ee_frame}' in '{self.planning_frame}', hand axes from '{self.rig_frame}'.")

    # ---------------------------------------------------------------- inputs
    def now(self):
        return self.get_clock().now()

    def on_engaged(self, msg):
        self.hand_engaged = msg.data

    def on_delta(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.delta = (np.array([p.x, p.y, p.z]), quat_to_mat((q.x, q.y, q.z, q.w)))
        self.delta_time = self.now()

    def on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in self.joint_names):
            self.joints = np.array([pos[n] for n in self.joint_names])

    def on_servo_status(self, msg):
        if msg.code != self.last_status:
            self.last_status = msg.code
            if msg.code != 0:
                self.get_logger().warn(f"Servo: {msg.message}")

    def on_go_home(self, request, response):
        self.release("going home")
        self.state, self.home_until = "homing", None
        response.success, response.message = True, "Moving to the home pose"
        return response

    def lookup(self, parent, child):
        """Pose of `child` in `parent` from TF: (position, rotation matrix), or None if not available yet."""
        try:
            t = self.tf.lookup_transform(parent, child, Time())
        except Exception:
            return None
        tr, q = t.transform.translation, t.transform.rotation
        return np.array([tr.x, tr.y, tr.z]), quat_to_mat((q.x, q.y, q.z, q.w))

    # ---------------------------------------------------------------- start-up steps
    def do_homing(self):
        """Move to the home pose, and make sure the arm really goes there. The trajectory controller
        subscribes to its command topic before it is switched on and drops anything it gets in between,
        so if the arm hasn't started moving shortly after a command, the command is sent again."""
        if self.joints is None or self.pub_traj.get_subscription_count() == 0:
            return self.wait_log("Waiting for the arm (joint states and its trajectory controller)...")
        home = np.array(self.home)
        off = float(np.max(np.abs(self.joints - home)))
        if self.home_until is None:
            if off < 0.02:                                     # already there
                return self.finish_homing()
            traj = JointTrajectory()
            traj.joint_names = self.joint_names
            point = JointTrajectoryPoint(positions=self.home, velocities=[0.0] * len(self.home))
            secs = int(self.home_duration)
            point.time_from_start = DurationMsg(sec=secs, nanosec=int((self.home_duration - secs) * 1e9))
            traj.points = [point]
            self.pub_traj.publish(traj)
            self.home_sent, self.home_q0 = self.now(), self.joints.copy()
            self.home_until = self.now() + Duration(seconds=self.home_duration + 1.0)
            self.get_logger().info(f"Moving to the home pose ({self.home_duration:.0f} s)...")
            return
        waited = (self.now() - self.home_sent).nanoseconds * 1e-9
        moved = float(np.max(np.abs(self.joints - self.home_q0)))
        if waited > 1.5 and moved < 0.01 and off > 0.05:
            self.get_logger().warn("The arm didn't respond to the home command (its controller may still be "
                                   "starting up). Sending it again.")
            self.home_until = None
            return
        if self.now() < self.home_until and off > 0.01:
            return
        if off > 0.1:
            self.get_logger().warn(f"Home pose not quite reached (worst joint off by {np.degrees(off):.0f} deg).")
        self.finish_homing()

    def finish_homing(self):
        self.state = "servo_setup" if self.servo_requests is None else "ready"
        if self.state == "ready":
            self.get_logger().info("At home. Following the hand again when it engages.")

    def do_servo_setup(self):
        if self.servo_requests is None:
            if not (self.cli_type.service_is_ready() and self.cli_pause.service_is_ready()):
                return self.wait_log("Waiting for MoveIt Servo (servo_node)...")
            self.servo_requests = [
                self.cli_type.call_async(ServoCommandType.Request(command_type=ServoCommandType.Request.TWIST)),
                self.cli_pause.call_async(SetBool.Request(data=False)),
            ]
            return
        if not all(f.done() for f in self.servo_requests):
            return
        if not all(f.result() is not None and f.result().success for f in self.servo_requests):
            self.get_logger().warn("Servo didn't accept the twist mode; trying again.")
            self.servo_requests = None
            return
        self.state = "ready"
        self.get_logger().info("Servo is in twist mode. Ready: the arm follows the hand while /hand/engaged is True.")

    def wait_log(self, text):
        if (self.now() - self.last_wait_log).nanoseconds > 3e9:
            self.get_logger().info(text)
            self.last_wait_log = self.now()

    # ---------------------------------------------------------------- following the hand
    def set_active(self, value):
        self.pub_active.publish(Bool(data=value))

    def release(self, why):
        if self.clutch.engaged:
            self.clutch.release()
            self.send_twist(np.zeros(3), np.zeros(3))
            self.set_active(False)
            self.get_logger().info(f"Stopped following ({why}).")

    def send_twist(self, v, w):
        msg = TwistStamped()
        msg.header.stamp = self.now().to_msg()
        msg.header.frame_id = self.planning_frame
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = (float(x) for x in v)
        msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z = (float(x) for x in w)
        self.pub_twist.publish(msg)

    def loop(self):
        if self.state == "homing":
            return self.do_homing()
        if self.state == "servo_setup":
            return self.do_servo_setup()

        fresh = self.delta_time is not None and (self.now() - self.delta_time).nanoseconds * 1e-9 < self.hand_timeout
        want = self.hand_engaged and fresh
        if not want:
            return self.release("hand not engaged" if not self.hand_engaged else "hand messages stopped")

        ee = self.lookup(self.planning_frame, self.ee_frame)
        if ee is None:
            return self.wait_log(f"Waiting for TF {self.planning_frame} -> {self.ee_frame}...")
        if not self.clutch.engaged:
            rig = self.lookup(self.planning_frame, self.rig_frame)
            if rig is None:
                return self.wait_log(f"Waiting for TF {self.planning_frame} -> {self.rig_frame} (static transform)...")
            self.clutch.M = rig[1]
            self.clutch.engage(ee[0], ee[1], *self.delta)
            self.reference.reset(ee[0], ee[1])
            self.set_active(True)
            self.get_logger().info("Engaged: the arm is following the hand.")

        p_t, R_t = self.clutch.target(*self.delta)
        p_r, R_r, v_r, w_r = self.reference.step(p_t, R_t, self.dt)
        v, w = follow_command(ee[0], ee[1], p_r, R_r, v_r, w_r, self.k_track, self.v_max, self.w_max)
        self.send_twist(v, w)
        if (self.now() - self.last_target_pub).nanoseconds > 5e7:           # 20 Hz is plenty for RViz
            self.last_target_pub = self.now()
            target = PoseStamped()
            target.header.stamp = self.now().to_msg()
            target.header.frame_id = self.planning_frame
            target.pose.position.x, target.pose.position.y, target.pose.position.z = (float(x) for x in p_t)
            o = target.pose.orientation
            o.x, o.y, o.z, o.w = (float(x) for x in mat_to_quat(R_t))
            self.pub_target.publish(target)


def main():
    rclpy.init()
    node = TeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
