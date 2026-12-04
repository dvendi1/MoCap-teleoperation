#!/usr/bin/env bash
# setup_laptop.sh - one-time setup so a Linux laptop matches the course: Docker + the course's
# ROS 2 Jazzy image (Kinova driver, MoveIt and Gazebo already inside), then builds this repo's
# ROS workspace (ros2_ws) inside that container.
#
# The repo must be cloned inside ~/workspaces, the folder the container can see (as in the labs):
#   cd ~/workspaces && git clone https://github.com/dvendi1/MoCap-teleoperation.git
#   bash MoCap-teleoperation/setup_laptop.sh
#
# Safe to run again: it only adds what is missing, then rebuilds.
set -eo pipefail

IMAGE="ghcr.io/mems-intro-to-robotics/mems-robotics-toolkit:kinova-jazzy-latest"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

step() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }
fail() { printf '\n\033[1;31mSTOPPED: %s\033[0m\n' "$*"; exit 1; }
[[ -f "$REPO/ros2_ws/src/hand_teleop/package.xml" ]] || fail "Can't find ros2_ws/src/hand_teleop next to this script."
[[ "$REPO" == "$HOME/workspaces/"* ]] || fail "Move or clone the repo into ~/workspaces first (the container only sees that folder):
    mkdir -p ~/workspaces && cd ~/workspaces && git clone https://github.com/dvendi1/MoCap-teleoperation.git"
WS_IN="/root/workspaces/${REPO#"$HOME"/workspaces/}/ros2_ws"      # the same folder, as the container sees it

if ! command -v docker >/dev/null; then
    step "Installing Docker (asks for your password)"
    sudo apt update
    sudo apt install -y docker.io x11-xserver-utils
    sudo usermod -aG docker "$USER"          # docker without sudo, after you log out and back in
fi
docker_up() { docker info >/dev/null 2>&1 || sudo docker info >/dev/null 2>&1; }
if ! docker_up; then                         # e.g. WSL, where nothing starts Docker by itself
    step "Starting Docker"
    sudo systemctl start docker 2>/dev/null || sudo service docker start
    for _ in 1 2 3 4 5 6 7 8 9 10; do docker_up && break; sleep 1; done
    docker_up || fail "Docker won't start. Try: sudo service docker start"
fi
DOCKER=(docker)
docker info >/dev/null 2>&1 || DOCKER=(sudo docker)

# WSL (Linux inside Windows): hand_pose.py on Windows reaches ROS here at 127.0.0.1 only in mirrored mode
WSL_MODE=""
if grep -qi microsoft /proc/version 2>/dev/null; then
    WSL_MODE="$(wslinfo --networking-mode 2>/dev/null || true)"
    [[ -z "$WSL_MODE" ]] && { ip link show loopback0 >/dev/null 2>&1 && WSL_MODE=mirrored || WSL_MODE=nat; }
fi

if ! "${DOCKER[@]}" image inspect "$IMAGE" >/dev/null 2>&1; then
    step "Downloading the course ROS 2 image (several GB, only the first time)"
    "${DOCKER[@]}" pull "$IMAGE" || fail "Download failed. If it says 'no space left on device', free some disk and run this again."
fi

step "Building ros2_ws inside the container"
# shellcheck disable=SC2016   # the $ signs are meant for the shell inside the container
"${DOCKER[@]}" run --rm -e HOST_UID="$(id -u)" -e HOST_GID="$(id -g)" \
    -v "$HOME/workspaces:/root/workspaces" -w "$WS_IN" "$IMAGE" bash -c '
        set -e
        for f in /opt/ros/*/setup.bash; do source "$f"; done
        command -v colcon >/dev/null || { echo "No ROS build tools found in the image."; exit 1; }
        colcon build --symlink-install
        chown -R "$HOST_UID:$HOST_GID" build install log     # files stay yours, not owned by root
    '

# let the hand messages in if the firewall is switched on (it's off on a normal Ubuntu install)
if command -v ufw >/dev/null && sudo ufw status | grep -q "Status: active"; then
    sudo ufw allow 5005/udp
fi

step "Done"
if [[ -n "$WSL_MODE" ]]; then
    echo "WSL: on Windows, hand_pose.py and fake_hand.py send to 127.0.0.1:5005 by default - no --udp needed."
    if [[ "$WSL_MODE" != mirrored ]]; then
        printf '\033[1;33m%s\033[0m\n' "WSL networking is '$WSL_MODE', so Windows can't reach ROS here yet. Turn on mirrored mode:" \
            "  1. Put these two lines in C:\\Users\\<you>\\.wslconfig :   [wsl2]   and   networkingMode=mirrored" \
            "  2. In PowerShell: wsl --shutdown     then open Ubuntu again."
    fi
else
    echo "This computer's IP address(es): $(hostname -I)"
fi
echo
echo "Each terminal you need:   bash $REPO/container.sh"
echo "then inside it:           source install/setup.bash"
echo "Whole pipeline in Gazebo with a made-up hand:"
echo "  ros2 launch hand_teleop_bringup sim.launch.py fake_hand:=true"
echo "Lighter, without Gazebo:  ros2 launch hand_teleop_bringup sim.launch.py robot:=mock fake_hand:=true"
if ! id -nG | grep -qw docker; then
    echo
    echo "Log out and back in once, so Docker works without sudo (WSL: close Ubuntu and open it again)."
fi
