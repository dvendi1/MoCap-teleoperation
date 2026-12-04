from glob import glob

from setuptools import setup

package_name = "hand_teleop_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="dylan",
    maintainer_email="todo@todo.todo",
    description="Launch files and settings for the hand controller with the Kinova Gen3 Lite.",
    license="MIT",
)
