# MoCap-teleoperation

An intuitive hand-tracking controller for a Kinova Gen3 Lite arm. Two Arducam OV9281 global-shutter
cameras watch your hand, MediaPipe finds it in both pictures, and the two views are triangulated into a
3D position and orientation. Hold your hand still for a second to set the zero; from then on the arm
follows how far your hand has moved and turned.

```
Windows PC with the cameras                           Linux laptop / lab PC (course ROS 2 Jazzy container)
tracker/hand_pose.py  ── UDP, port 5005 ──▶  ros2 run hand_teleop bridge ──▶ /hand/pose_delta, /hand/engaged, ...
```

| Folder | What's in it |
|---|---|
| `tracker/` | Camera test, calibration and live tracking (runs on Windows with the cameras) |
| `ros2_ws/src/hand_teleop/` | ROS 2 package: the UDP-to-ROS bridge, and a fake hand for testing without cameras |
| `cad/` | The all-PLA camera rig: print files, assembly, build drawing ([cad/README.md](cad/README.md)) |
| `tests/` | Simulated cameras and hand, to test the code without hardware |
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

## ROS topics

| Topic | Type | Meaning |
|---|---|---|
| `/hand/pose` | `geometry_msgs/PoseStamped` | Hand pose in the rig frame (pinch point + orientation) |
| `/hand/pose_delta` | `geometry_msgs/PoseStamped` | Movement and rotation since the baseline; only while engaged |
| `/hand/aperture` | `std_msgs/Float32` | Thumb-tip to index-tip distance, metres (for the gripper) |
| `/hand/engaged` | `std_msgs/Bool` | True only while the hand is tracked, the baseline is set and messages arrive |
| TF `hand_rig` → `hand` | | Watch the hand in RViz (fixed frame `hand_rig`) |

Rig frame: x to your right, y away from you, z up, metres. Quaternions are (x, y, z, w). The hand's axes
follow the Gen3 Lite `tool_frame`: z out of the "gripper" (wrist to pinch point), x along the jaws (thumb to index).

**Safety:** anything that moves the arm should move it only while `/hand/engaged` is True.

## Tests (no hardware needed)

They simulate both cameras on the rig and a moving hand. They need `pip install cadquery vtk` on top of
the tracker requirements. Run from the repo folder, in this order:

```
python tests/test_calibrate.py      # makes the simulated calibration the others use
python tests/test_hand_pose.py
python tests/fake_live.py           # the whole live program, with fake cameras (add --sequential to compare)
python tests/fake_calib_live.py
```
