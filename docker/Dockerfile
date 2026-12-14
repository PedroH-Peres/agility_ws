# Reproducible environment for the Agility A2 Flex Ultra simulation:
# Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress and all dependencies.
#
# Build from the repository root (submodules and Git LFS files checked out):
#
#   docker build -f docker/Dockerfile -t agility_sim .              # workspace built
#   docker build -f docker/Dockerfile --target dev -t agility_dev .  # dependencies only
#
# Run with GUI: docker/run.sh (see README, "Docker").

# ---------------------------------------------------------------------------
# dev: dependencies only (used by .devcontainer, workspace mounted from host)
FROM osrf/ros:humble-desktop AS dev

ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000

ENV DEBIAN_FRONTEND=noninteractive

# Dependencies of the workspace packages (rosdep keys resolved for Humble)
RUN apt-get update && apt-get install -y --no-install-recommends \
        git git-lfs sudo \
        python3-colcon-common-extensions python3-rosdep python3-pip \
        python3-numpy python3-yaml python3-scipy \
        ros-humble-rmw-cyclonedds-cpp \
        ros-humble-ros-gz \
        ros-humble-gz-ros2-control \
        ros-humble-ros2-control \
        ros-humble-ros2-controllers \
        ros-humble-depth-image-proc \
        ros-humble-robot-localization \
        ros-humble-pointcloud-to-laserscan \
        ros-humble-slam-toolbox \
        ros-humble-nav2-map-server \
        ros-humble-navigation2 \
        ros-humble-nav2-mppi-controller \
        ros-humble-rclcpp-components \
        ros-humble-xacro \
        ros-humble-robot-state-publisher \
        ros-humble-joint-state-publisher \
        ros-humble-joint-state-publisher-gui \
        ros-humble-realsense2-description \
        ros-humble-sensor-msgs-py \
        ros-humble-tf2-ros-py \
        ros-humble-ament-cmake-pytest \
        ros-humble-ament-lint-auto \
        ros-humble-ament-lint-common \
        mesa-utils libgl1-mesa-dri libegl1 \
    && rm -rf /var/lib/apt/lists/*

# trimesh is not packaged for Ubuntu 22.04 (rosdep key python3-trimesh-pip).
# Pinned to the version used in development: prepare_urdf.py fits the
# collision primitives with it
RUN pip3 install --no-cache-dir "trimesh==4.12.2"

# Non-root user with the host's UID/GID, so files in a mounted workspace keep
# the right owner
RUN groupadd --gid ${USER_GID} ${USERNAME} \
    && useradd --uid ${USER_UID} --gid ${USER_GID} --create-home \
        --shell /bin/bash --groups sudo,video ${USERNAME} \
    && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME}

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh \
    && echo 'source /entrypoint.sh' >> /home/${USERNAME}/.bashrc

USER ${USERNAME}
WORKDIR /home/${USERNAME}/agility_ws

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]

# ---------------------------------------------------------------------------
# runtime: workspace copied and built inside the image
FROM dev AS runtime

COPY --chown=${USERNAME}:${USERNAME} src src

RUN bash -c "source /opt/ros/humble/setup.bash \
    && colcon build --event-handlers console_direct- \
    && rm -rf build log"
