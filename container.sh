#!/usr/bin/env bash
# container.sh - open a terminal inside the course's ROS 2 Jazzy container, in this repo's ros2_ws.
#
#   bash ~/workspaces/MoCap-teleoperation/container.sh
#
# The first time, it starts the container (same settings as the labs: host networking, RViz/Gazebo
# windows, ~/workspaces shared). Run it again in more terminals to open more shells in the same container.
# Closing the FIRST terminal stops the container (and the others); your files in ~/workspaces stay.
set -eo pipefail

IMAGE="ghcr.io/mems-intro-to-robotics/mems-robotics-toolkit:kinova-jazzy-latest"
NAME="hand"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[[ "$REPO" == "$HOME/workspaces/"* ]] || { echo "The repo must be inside ~/workspaces (the container only sees that folder)."; exit 1; }
WS_IN="/root/workspaces/${REPO#"$HOME"/workspaces/}/ros2_ws"

DOCKER=(docker)
docker info >/dev/null 2>&1 || DOCKER=(sudo docker)       # until you log out and in after setup

if "${DOCKER[@]}" ps --format '{{.Names}}' | grep -qx "$NAME"; then
    exec "${DOCKER[@]}" exec -it -w "$WS_IN" "$NAME" bash
fi

xhost +local:docker >/dev/null 2>&1 || true              # lets RViz and Gazebo open windows
GPU=()
if "${DOCKER[@]}" info 2>/dev/null | grep -qi "runtimes:.*nvidia"; then
    GPU=(--gpus all)                                     # only if this computer has NVIDIA's Docker support
fi
exec "${DOCKER[@]}" run --rm -it --name "$NAME" --net=host "${GPU[@]}" \
    -e DISPLAY="$DISPLAY" -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$HOME/workspaces:/root/workspaces" \
    -w "$WS_IN" "$IMAGE"
