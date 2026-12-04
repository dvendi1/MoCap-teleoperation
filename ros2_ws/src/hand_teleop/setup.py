from setuptools import setup

package_name = "hand_teleop"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="dylan",
    maintainer_email="todo@todo.todo",
    description="Hand-tracking controller: hand poses over UDP -> ROS 2 topics.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "bridge = hand_teleop.hand_pose_bridge:main",      # ros2 run hand_teleop bridge
            "fake_hand = hand_teleop.fake_hand:main",          # ros2 run hand_teleop fake_hand
            "teleop = hand_teleop.teleop_node:main",           # ros2 run hand_teleop teleop
            "gripper = hand_teleop.gripper_node:main",         # ros2 run hand_teleop gripper
        ],
    },
)
