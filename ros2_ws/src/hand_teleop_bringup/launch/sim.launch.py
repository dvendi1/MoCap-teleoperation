"""
sim.launch.py - the whole hand-controller pipeline with a Kinova Gen3 Lite.

    ros2 launch hand_teleop_bringup sim.launch.py fake_hand:=true     Gazebo + made-up hand motion
    ros2 launch hand_teleop_bringup sim.launch.py                     Gazebo, waiting for hand_pose.py
    ros2 launch hand_teleop_bringup sim.launch.py robot:=mock         no physics, much lighter (RViz view)
    ros2 launch hand_teleop_bringup sim.launch.py robot:=none         the arm is started separately

Starts
  the robot           Gazebo (kortex_bringup) or mock hardware, with its controllers
  servo_node          MoveIt Servo: turns gripper velocities into joint motion, checks collisions
  hand_pose_bridge    hand_pose.py's UDP messages -> /hand/* topics
  teleop_node         clutch, scaling, workspace box -> velocity commands for Servo
  gripper_node        finger gap -> gripper
  hand_rig frame      how your hand's directions map onto the robot (rig_yaw)
  fake_hand           optional: made-up hand motion instead of the cameras

Arguments
  robot      gazebo (default) | mock | none
  fake_hand  false (default) | true
  rviz       auto (default: on for mock, off for gazebo) | true | false
  rig_yaw    -1.5708 (default): you sit behind the robot, facing the way it faces.
             1.5708 if you sit facing the robot.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def launch_setup(context):
    robot = LaunchConfiguration("robot").perform(context)
    fake_hand = LaunchConfiguration("fake_hand").perform(context).lower() == "true"
    rviz = LaunchConfiguration("rviz").perform(context).lower()
    rig_yaw = LaunchConfiguration("rig_yaw").perform(context)
    if robot not in ("gazebo", "mock", "none"):
        raise RuntimeError(f"robot:={robot} is not one of gazebo, mock, none")
    if rviz == "auto":
        rviz = "true" if robot == "mock" else "false"
    sim_time = robot == "gazebo"
    common = {"use_sim_time": sim_time}

    here = get_package_share_directory("hand_teleop_bringup")
    teleop_yaml = os.path.join(here, "config", "teleop.yaml")
    with open(os.path.join(here, "config", "servo_gen3_lite.yaml")) as f:
        servo_params = yaml.safe_load(f)

    actions = []
    kortex_launch = os.path.join(get_package_share_directory("kortex_bringup"), "launch")
    if robot == "gazebo":
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(kortex_launch, "kortex_sim_control.launch.py")),
            launch_arguments={
                "sim_gazebo": "true",
                "robot_type": "gen3_lite",
                "dof": "6",
                "gripper": "gen3_lite_2f",
                "robot_name": "gen3_lite",
                "use_sim_time": "true",
                "launch_rviz": rviz,
            }.items()))
    elif robot == "mock":
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(kortex_launch, "gen3_lite.launch.py")),
            launch_arguments={
                "robot_ip": "yyy.yyy.yyy.yyy",
                "use_fake_hardware": "true",
                "launch_rviz": rviz,
            }.items()))

    # The robot model for Servo, built the same way as kinova_gen3_lite_moveit_config's own sim.launch.py
    moveit_config = (
        MoveItConfigsBuilder("gen3_lite_gen3_lite_2f", package_name="kinova_gen3_lite_moveit_config")
        .robot_description(mappings={
            "robot_ip": "xxx.yyy.zzz.www",
            "use_fake_hardware": "true" if robot == "mock" else "false",
            "gripper": "gen3_lite_2f",
            "dof": "6",
            "sim_gazebo": "true" if robot == "gazebo" else "false",
            "moveit_active": "true",
        })
        .to_moveit_configs()
    )
    actions.append(Node(
        package="moveit_servo",
        executable="servo_node",
        name="servo_node",
        output="screen",
        parameters=[
            {"moveit_servo": servo_params},
            # the acceleration-limiting smoothing plugin reads these two
            {"update_period": servo_params["publish_period"], "planning_group_name": servo_params["move_group_name"]},
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
            common,
        ],
    ))

    # Where the camera rig sits relative to the robot. Only its rotation matters for control (it maps
    # "hand moved right / away / up" onto robot directions); the position only places it in RViz.
    actions.append(Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="hand_rig_frame",
        output="log",
        arguments=["--x", "0.35", "--y", "0", "--z", "0", "--yaw", rig_yaw, "--pitch", "0", "--roll", "0",
                   "--frame-id", "base_link", "--child-frame-id", "hand_rig"],
        parameters=[common],
    ))

    for executable, name in (("bridge", "hand_pose_bridge"), ("teleop", "teleop_node"), ("gripper", "gripper_node")):
        actions.append(Node(package="hand_teleop", executable=executable, name=name, output="screen",
                            parameters=[teleop_yaml, common]))
    if fake_hand:
        actions.append(Node(package="hand_teleop", executable="fake_hand", name="fake_hand", output="log"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="gazebo", description="gazebo | mock | none"),
        DeclareLaunchArgument("fake_hand", default_value="false", description="true = made-up hand motion"),
        DeclareLaunchArgument("rviz", default_value="auto", description="auto | true | false"),
        DeclareLaunchArgument("rig_yaw", default_value="-1.5708",
                              description="rotation of the camera rig about vertical, relative to the robot"),
        OpaqueFunction(function=launch_setup),
    ])
