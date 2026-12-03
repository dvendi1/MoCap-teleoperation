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
DOCKER=(docker)
docker info >/dev/null 2>&1 || DOCKER=(sudo docker)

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
echo "This laptop's IP address(es): $(hostname -I)"
echo
echo "Each terminal you need:   bash $REPO/container.sh"
echo "then inside it:           source install/setup.bash"
echo "  terminal 1:  ros2 run hand_teleop bridge"
echo "  terminal 2:  ros2 run hand_teleop fake_hand      (test motion, no cameras)"
echo "  terminal 3:  ros2 topic echo /hand/engaged"
if ! id -nG | grep -qw docker; then
    echo
    echo "Log out and back in once, so Docker works without sudo."
fi
