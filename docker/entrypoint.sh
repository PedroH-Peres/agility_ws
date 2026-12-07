#!/bin/bash
# Source ROS 2 and the workspace, then run the command (default: bash).
# Also sourced from ~/.bashrc, so new shells in the container get the same
# environment.

source /opt/ros/humble/setup.bash

# GPU render nodes (/dev/dri/renderD*) belong to the host's "render" group,
# whose GID differs between machines. Without access, Gazebo's rendering
# sensors (lidar, cameras) and GUI fail. The container has its own copies of
# the device nodes, so this does not change permissions on the host.
for node in /dev/dri/renderD*; do
    if [ -e "$node" ] && [ ! -w "$node" ]; then
        sudo chmod a+rw "$node" 2> /dev/null || true
    fi
done

# Hybrid laptops (Intel + NVIDIA): without the NVIDIA container toolkit
# (docker run --gpus all) the container has no NVIDIA driver libraries, and
# EGL fails on the NVIDIA device it tries first. Hide the NVIDIA nodes inside
# the container so Mesa renders on the Intel/AMD GPU.
if [ ! -e /usr/share/glvnd/egl_vendor.d/10_nvidia.json ]; then
    for node in /dev/dri/card* /dev/dri/renderD*; do
        [ -e "$node" ] || continue
        driver=$(basename "$(readlink -f "/sys/class/drm/$(basename "$node")/device/driver")" 2> /dev/null)
        if [ "$driver" = "nvidia" ]; then
            sudo rm -f "$node" 2> /dev/null || true
        fi
    done
fi

WORKSPACE="$HOME/agility_ws"

# Image build (runtime target) installs to install/; the dev container builds
# a mounted workspace into install_container/ to keep the host's build intact
for install in "$WORKSPACE/install_container" "$WORKSPACE/install"; do
    if [ -f "$install/setup.bash" ]; then
        source "$install/setup.bash"
        break
    fi
done

# When sourced (from .bashrc) stop here; when run as entrypoint, exec the command
if [ "${BASH_SOURCE[0]}" = "$0" ]; then
    exec "$@"
fi
