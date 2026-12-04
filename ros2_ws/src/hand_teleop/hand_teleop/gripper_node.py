#!/usr/bin/env python3
"""
gripper_node - opens and closes the Kinova gripper with your thumb-to-index distance.

    ros2 run hand_teleop gripper        (normally started by the bringup launch file)

/hand/aperture (metres) is mapped linearly onto the gripper position: fingers apart (aperture_open)
-> gripper open (position_open), fingers together (aperture_closed) -> gripper closed (position_closed).
A new goal is sent only while /hand/engaged is True, only when the position changes by more than
`deadband`, and at most every `min_interval_s`, so the gripper isn't flooded with goals.

Topics in:  /hand/aperture (std_msgs/Float32), /hand/engaged (std_msgs/Bool)
Action out: /gen3_lite_2f_gripper_controller/gripper_cmd (control_msgs/action/GripperCommand)
"""
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import GripperCommand
from std_msgs.msg import Bool, Float32


def aperture_to_position(aperture, a_open, a_closed, pos_open, pos_closed):
    """Linear map from finger gap to gripper position, clamped to the range."""
    s = (aperture - a_closed) / (a_open - a_closed)          # 1 = open, 0 = closed
    s = min(1.0, max(0.0, s))
    return pos_closed + s * (pos_open - pos_closed)


class GripperNode(Node):
    def __init__(self):
        super().__init__("gripper_node")
        p = self.declare_parameter
        self.a_open = float(p("aperture_open", 0.08).value)
        self.a_closed = float(p("aperture_closed", 0.02).value)
        self.pos_open = float(p("position_open", 0.0).value)
        self.pos_closed = float(p("position_closed", 0.8).value)
        self.max_effort = float(p("max_effort", 100.0).value)
        self.deadband = float(p("deadband", 0.05).value)
        self.min_interval = float(p("min_interval_s", 0.15).value)
        self.only_engaged = bool(p("only_when_engaged", True).value)
        action = p("action", "/gen3_lite_2f_gripper_controller/gripper_cmd").value
        self.client = ActionClient(self, GripperCommand, action)
        self.create_subscription(Float32, "hand/aperture", self.on_aperture, 10)
        self.create_subscription(Bool, "hand/engaged", self.on_engaged, 10)
        self.engaged = False
        self.last_sent = None
        self.last_time = None
        self.warned = False
        self.get_logger().info(f"Gripper follows the finger gap via {action}")

    def on_engaged(self, msg):
        self.engaged = msg.data

    def on_aperture(self, msg):
        if self.only_engaged and not self.engaged:
            return
        if not self.client.server_is_ready():
            if not self.warned:
                self.get_logger().info("Waiting for the gripper action server...")
                self.warned = True
            return
        pos = aperture_to_position(msg.data, self.a_open, self.a_closed, self.pos_open, self.pos_closed)
        now = self.get_clock().now()
        if self.last_sent is not None:
            if abs(pos - self.last_sent) < self.deadband:
                return
            if (now - self.last_time).nanoseconds * 1e-9 < self.min_interval:
                return
        goal = GripperCommand.Goal()
        goal.command.position = float(pos)
        goal.command.max_effort = self.max_effort
        self.client.send_goal_async(goal)                 # a new goal replaces the previous one
        self.last_sent, self.last_time = pos, now


def main():
    rclpy.init()
    node = GripperNode()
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
