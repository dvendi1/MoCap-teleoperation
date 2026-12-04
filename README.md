# MoCap-teleoperation

An intuitive hand-tracking controller for a Kinova Gen3 Lite arm. Two Arducam OV9281 global-shutter
cameras watch your hand, MediaPipe finds it in both pictures, and the two views are triangulated into a
3D position and orientation. Hold your hand still for a second to set the zero; from then on the arm
follows how far your hand has moved and turned.

```
Windows PC with the cameras         ROS 2 Jazzy (course container: WSL, Linux laptop or lab PC)
tracker/hand_pose.py ── UDP 5005 ──▶ hand_pose_bridge ──▶ /hand/* ──▶ teleop_node ──▶ MoveIt Servo ──▶ Gen3 Lite
   (or fake_hand.py)                                               └─▶ gripper_node ──────────────▶ gripper
```

| Folder | What's in it |
|---|---|
| `tracker/` | Camera test, calibration and live tracking (runs on Windows with the cameras) |
| `ros2_ws/src/hand_teleop/` | ROS 2 nodes: UDP-to-ROS bridge, teleop (arm follows the hand), gripper, fake hand |
| `ros2_ws/src/hand_teleop_bringup/` | Launch file and settings: runs the whole pipeline with Gazebo, mock hardware or the real arm |
| `cad/` | The all-PLA camera rig: print files, assembly, build drawing ([cad/README.md](cad/README.md)) |
| `tests/` | Simulated cameras, hand and arm, to test the code without hardware or ROS |
| `setup_laptop.sh`, `container.sh` | Set up a Linux laptop with the course container, and open terminals in it |

## Windows: the cameras and tracker

Get the code (with [Git for Windows](https://git-scm.com/download/win), or Code → Download ZIP on GitHub):

```
cd C:\Users\dylan
git clone https://github.com/dvendi1/MoCap-teleoperation.git
cd MoCap-teleoperation
python -m venv .venv
.venv\Scripts\activate
python -m pip install -r tracker\requirements.txt
cd tracker
```

Then, from `tracker\` with the venv active (`1 2` = the TOP and SIDE camera numbers; yours may differ):

| Step | Command |
|---|---|
| 1. Find the camera numbers, then check both cameras and the hand detection | `python desk_test.py --find`, then `python desk_test.py 1 2` |
| 2. Print the calibration board (at 100%) | `python calibrate.py board` |
| 3. Calibrate: move the board around, C when the counters are green, then lay it flat and press O | `python calibrate.py run 1 2 --square 30` |
| 4. Track the hand and send it to ROS | `python hand_pose.py --udp <ROS computer IP>:5005` |
| See the messages on Windows instead | `python listen_udp.py` in a second terminal |
| Test the network link without cameras | `python fake_hand.py --udp <ROS computer IP>:5005` |

`hand_pose.py` keys: **B** new baseline (hold still 1 s), **F** switch orientation method, **Q** quit.
Add `--log run1.csv` to save the poses, or `--sequential` to compare against one-camera-at-a-time.

Already calibrated in another folder? Copy `calibration.json` (and `hand_landmarker.task`, to skip the
download) into `tracker\`.

## Linux laptop: ROS 2

The laptop uses the same ROS 2 Jazzy container as the labs, so it matches the class VM and lab PCs.

```
mkdir -p ~/workspaces && cd ~/workspaces
git clone https://github.com/dvendi1/MoCap-teleoperation.git
bash MoCap-teleoperation/setup_laptop.sh          # Docker + course image (several GB, once) + build
```

Log out and back in once. Then, in each terminal you need:

```
bash ~/workspaces/MoCap-teleoperation/container.sh     # first one starts the container, others join it
source install/setup.bash
```

```
ros2 run hand_teleop bridge          # terminal 1: listens for the hand on UDP port 5005
ros2 run hand_teleop fake_hand       # terminal 2: made-up hand motion, to test without cameras
ros2 topic echo /hand/engaged        # terminal 3: watch it engage and disengage
```

**WSL (Linux inside Windows), on the same PC as the cameras:** the tracker runs on Windows and ROS runs in
WSL, and they talk over `127.0.0.1`. That needs WSL's mirrored networking (Windows 11 22H2 or newer): put
these two lines in `C:\Users\<you>\.wslconfig`, then run `wsl --shutdown` in PowerShell and reopen Ubuntu.

```
[wsl2]
networkingMode=mirrored
```

Then follow the Linux laptop steps above inside Ubuntu. On Windows, `hand_pose.py` needs no `--udp`.
To check the link before installing anything else: run `python3 tracker/listen_udp.py` in Ubuntu and
`python fake_hand.py` on Windows; the messages should print in Ubuntu.

**Class VM or lab PC** (Docker and the image are already there): clone into `~/workspaces` the same way,
then in your lab container:

```
cd ~/workspaces/MoCap-teleoperation/ros2_ws && colcon build --symlink-install && source install/setup.bash
```

## The whole pipeline in simulation

Inside the container (after `source install/setup.bash`), one command starts everything: the Gen3 Lite in
Gazebo, MoveIt Servo, the bridge, the teleop and gripper nodes, and a made-up hand:

```
ros2 launch hand_teleop_bringup sim.launch.py fake_hand:=true
```

The log should show, in order: `Moving to the home pose` (5 s), `Servo is in twist mode`,
`ENGAGED - hand is driving`, `Engaged: the arm is following the hand`. The gripper then draws two 5 cm
circles while turning back and forth and opening and closing, pauses when the fake hand is "lost", and
starts again.

| Variation | Command |
|---|---|
| Lighter: no physics, just RViz (good if Gazebo is slow in WSL) | `... sim.launch.py robot:=mock fake_hand:=true` |
| Real tracker instead of the fake hand | `... sim.launch.py`, then `python hand_pose.py` on Windows |
| You sit facing the robot rather than behind it | add `rig_yaw:=1.5708` |
| The real arm (its driver started separately, as in Lab 6 part 6) | `... sim.launch.py robot:=none` |
| Re-home the arm | `ros2 service call /teleop_node/go_home std_srvs/srv/Trigger` |

Handy checks in another container terminal: `ros2 topic echo /teleop/active`,
`ros2 topic echo /servo_node/status`, `rqt_graph`.

Settings (speed, scale, workspace box, home pose, gripper range) are in
`ros2_ws/src/hand_teleop_bringup/config/teleop.yaml`; edit and restart the launch, no rebuild needed.
The Gen3 Lite is slow to speed up and slow down, so the arm trails a fast hand by a few centimetres
rather than overshooting. `fake_hand --lap 4` shows that; the default 8 s per circle it follows within ~15 mm.

## ROS topics

| Topic | Type | Meaning |
|---|---|---|
| `/hand/pose` | `geometry_msgs/PoseStamped` | Hand pose in the rig frame (pinch point + orientation) |
| `/hand/pose_delta` | `geometry_msgs/PoseStamped` | Movement and rotation since the baseline; only while engaged |
| `/hand/aperture` | `std_msgs/Float32` | Thumb-tip to index-tip distance, metres (for the gripper) |
| `/hand/engaged` | `std_msgs/Bool` | True only while the hand is tracked, the baseline is set and messages arrive |
| TF `hand_rig` → `hand` | | Watch the hand in RViz (fixed frame `hand_rig`) |
| `/servo_node/delta_twist_cmds` | `geometry_msgs/TwistStamped` | teleop_node's velocity commands for MoveIt Servo |
| `/teleop/target` | `geometry_msgs/PoseStamped` | Where the gripper is being driven (base_link frame) |
| `/teleop/active` | `std_msgs/Bool` | True while the arm is following the hand |
| `/gen3_lite_2f_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | gripper_node's goals |

Rig frame: x to your right, y away from you, z up, metres. Quaternions are (x, y, z, w). The hand's axes
follow the Gen3 Lite `tool_frame`: z out of the "gripper" (wrist to pinch point), x along the jaws (thumb to index).

**Safety:** the arm moves only while `/hand/engaged` is True and hand messages keep arriving. teleop_node
keeps the target inside a workspace box, limits speed and acceleration, and MoveIt Servo checks for
collisions, joint limits and singularities. On the real arm, keep a hand near the e-stop anyway.

## Tests (no hardware needed)

Camera side: they simulate both cameras on the rig and a moving hand. They need `pip install cadquery vtk`
on top of the tracker requirements. Run from the repo folder, in this order:

```
python tests/test_calibrate.py      # makes the simulated calibration the others use
python tests/test_hand_pose.py
python tests/fake_live.py           # the whole live program, with fake cameras (add --sequential to compare)
python tests/fake_calib_live.py
```

ROS side, without ROS: the real node code on a small stand-in for rclpy, driving a kinematic model of
the Gen3 Lite (numpy and PyYAML only):

```
python tests/test_teleop_math.py
python tests/test_teleop_pipeline.py            # fake hand -> bridge -> teleop -> Servo stand-in -> arm model
python tests/test_teleop_pipeline.py --lap=4    # a hand faster than the arm can follow: must stay stable
```
