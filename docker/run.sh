#!/bin/bash
# Run the simulation image with GUI (X11) and GPU access.
#
#   docker/run.sh                       # interactive shell in the container
#   docker/run.sh ros2 launch agility_gazebo simulation.launch.py rviz:=true
#   docker/run.sh ros2 run agility_gazebo validate_sim.py
#
# AGILITY_IMAGE selects the image (default: agility_sim). The host network
# is shared, so ROS 2 nodes on the host (same ROS_DOMAIN_ID, workspace
# sourced) see the container's topics.

set -e

IMAGE="${AGILITY_IMAGE:-agility_sim}"

# Allow local containers to open windows on the X server
if command -v xhost > /dev/null && [ -n "$DISPLAY" ]; then
    xhost +local:docker > /dev/null
fi

# NVIDIA GPU only if the NVIDIA container toolkit is installed; otherwise
# Gazebo uses the GPU exposed through /dev/dri (Intel/AMD) or software
GPU_ARGS=()
if docker info 2> /dev/null | grep -qi 'runtimes:.*nvidia'; then
    GPU_ARGS=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all)
fi

DRI_ARGS=()
if [ -d /dev/dri ]; then
    DRI_ARGS=(--device /dev/dri)
fi

TTY_ARGS=(-i)
if [ -t 0 ]; then
    TTY_ARGS=(-it)
fi

exec docker run "${TTY_ARGS[@]}" --rm \
    --network host --ipc host \
    -e DISPLAY -e QT_X11_NO_MITSHM=1 \
    -e ROS_DOMAIN_ID \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    "${DRI_ARGS[@]}" "${GPU_ARGS[@]}" \
    "$IMAGE" "$@"
