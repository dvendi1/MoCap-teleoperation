#!/usr/bin/env python3
"""
hand_pose_bridge.py - ROS 2 node: receives hand_pose.py's UDP messages and publishes ROS topics.

Run it on the computer that has ROS 2 (Humble, Jazzy, ...), after building the workspace:
    ros2 run hand_teleop bridge
Then on the Windows tracking PC, point the tracker at that computer:
    python hand_pose.py --udp <ROS computer IP>:5005
(If ROS runs on the same machine, the default 127.0.0.1:5005 already works.)
No cameras yet? `ros2 run hand_teleop fake_hand` sends made-up hand motion to test with.

Topics published
  /hand/pose        geometry_msgs/PoseStamped  hand pose in the rig frame (pinch point + orientation)
  /hand/pose_delta  geometry_msgs/PoseStamped  movement + rotation since the baseline; only sent while engaged
  /hand/aperture    std_msgs/Float32           thumb-tip to index-tip distance, metres (for the gripper)
  /hand/engaged     std_msgs/Bool              True only while: hand tracked in both cameras AND baseline set
                                               AND not re-zeroing AND messages arriving. A robot controller
                                               should move ONLY while this is True.
  TF                hand_rig -> hand           so you can watch the hand in RViz (fixed frame: hand_rig)

Rig frame: x to your right, y away from you, z up (metres). Quaternions are (x, y, z, w).

Parameters (change with --ros-args -p name:=value):
  port (5005)   frame_id ("hand_rig")   timeout_s (0.25: engaged drops if no message for this long)
"""
import json
import socket

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_msgs.msg import Bool, Float32
from tf2_ros import TransformBroadcaster


def make_pose(stamp, frame_id, pos, quat):
    p = PoseStamped()
    p.header.stamp = stamp
    p.header.frame_id = frame_id
    p.pose.position.x, p.pose.position.y, p.pose.position.z = (float(v) for v in pos)
    o = p.pose.orientation
    o.x, o.y, o.z, o.w = (float(v) for v in quat)
    return p


class HandPoseBridge(Node):
    def __init__(self):
        super().__init__("hand_pose_bridge")
        self.port = int(self.declare_parameter("port", 5005).value)
        self.frame = str(self.declare_parameter("frame_id", "hand_rig").value)
        self.timeout = float(self.declare_parameter("timeout_s", 0.25).value)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", self.port))
        self.sock.setblocking(False)

        self.pub_pose = self.create_publisher(PoseStamped, "hand/pose", 10)
        self.pub_delta = self.create_publisher(PoseStamped, "hand/pose_delta", 10)
        self.pub_aperture = self.create_publisher(Float32, "hand/aperture", 10)
        self.pub_engaged = self.create_publisher(Bool, "hand/engaged", 10)
        self.tf = TransformBroadcaster(self)

        self.engaged = False
        self.last_rx = None
        self.count = 0
        self.create_timer(0.005, self.poll)          # read the socket 200 times a second
        self.create_timer(0.05, self.watchdog)       # stop if messages stop
        self.get_logger().info(f"Listening for hand poses on UDP port {self.port}")

    def poll(self):
        msg = None
        while True:                                  # drain everything waiting; keep the newest
            try:
                data, _ = self.sock.recvfrom(65536)
            except BlockingIOError:
                break
            try:
                msg = json.loads(data)
            except ValueError:
                continue
        if msg is None:
            return
        self.last_rx = self.get_clock().now()
        self.count += 1
        if self.count == 1:
            self.get_logger().info("Receiving hand poses.")
        self.publish(msg)

    def publish(self, m):
        stamp = self.get_clock().now().to_msg()
        if m.get("valid") and "abs_pos" in m:
            self.pub_pose.publish(make_pose(stamp, self.frame, m["abs_pos"], m["abs_quat"]))
            self.pub_aperture.publish(Float32(data=float(m["aperture"])))
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.frame
            t.child_frame_id = "hand"
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = \
                (float(v) for v in m["abs_pos"])
            r = t.transform.rotation
            r.x, r.y, r.z, r.w = (float(v) for v in m["abs_quat"])
            self.tf.sendTransform(t)
        engaged = bool(m.get("valid") and m.get("baseline_set") and not m.get("holding") and "pos" in m)
        if engaged:
            self.pub_delta.publish(make_pose(stamp, self.frame, m["pos"], m["quat"]))
        self.set_engaged(engaged)

    def set_engaged(self, value):
        if value != self.engaged:
            self.get_logger().info("ENGAGED - hand is driving" if value else "disengaged")
        self.engaged = value
        self.pub_engaged.publish(Bool(data=value))

    def watchdog(self):
        if not self.engaged:
            return
        age = (self.get_clock().now() - self.last_rx).nanoseconds * 1e-9 if self.last_rx else 1e9
        if age > self.timeout:
            self.get_logger().warn(f"No hand messages for {age:.2f} s - disengaging")
            self.set_engaged(False)


def main():
    rclpy.init()
    node = HandPoseBridge()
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
