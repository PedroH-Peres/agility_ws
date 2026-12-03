# Agility A2 Flex Ultra — Simulation

![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros)
![Gazebo](https://img.shields.io/badge/Gazebo-Fortress-orange)
![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)
![Status](https://img.shields.io/badge/Status-In_Development-yellow)
<p align="center">
  <img src="docs/images/agility_rviz.png" width="700">
</p>

<p align="center">
  <i>Agility A2 Flex Ultra — RViz2 visualization</i>
</p>

## Overview

ROS 2 simulation workspace for the Agility A2 Flex Ultra robotic platform, based on the OpenFleX robot description.

The project aims to provide a simulation environment for the future development and validation of robotic maintenance tasks in high-voltage power transmission systems.

## Objectives

- Simulate the complete robotic platform in Gazebo.
- Provide independent control of the robot subsystems.
- Simulate onboard sensors.
- Support multiple robots in the same environment.
- Provide a foundation for future robotic maintenance applications.

## Requirements

- Ubuntu 22.04 LTS
- ROS 2 Humble
- Gazebo Fortress
- Git and Git LFS
- Colcon
- Rosdep

## Installation

Clone the repository with its submodules:

```bash
git clone --recurse-submodules <repository-url> agility_ws
cd agility_ws
```

Download the required Git LFS assets:

```bash
git lfs install
git submodule foreach --recursive 'git lfs pull'
```

Install dependencies:

```bash
source /opt/ros/humble/setup.bash

rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

Build the workspace:

```bash
colcon build --symlink-install
source install/setup.bash
```

## Robot Visualization

Launch the robot model in RViz2:

```bash
ros2 launch agility_description display.launch.py
```

The Joint State Publisher GUI allows independent visualization of the robot joints.

## Gazebo Simulation

Launch the simulation environment:

```bash
ros2 launch agility_gazebo simulation.launch.py
```

The simulation launch automatically performs:

- Xacro to URDF generation.
- Missing inertial properties correction.
- Real hardware interface removal.
- Mesh path resolution.
- Negative collision mesh scale correction.
- URDF to SDF conversion and validation.
- Robot spawning in Gazebo Fortress.

Custom initial position:

```bash
ros2 launch agility_gazebo simulation.launch.py \
    robot_name:=agility_01 \
    x:=0.0 y:=0.0 z:=0.2
```

## Project Structure

```text
agility_ws/
├── src/
│   ├── agility_description/
│   └── openflex/
│       ├── base_model_interface_layer/
│       ├── lift_slide_description/
│       ├── openarmx_description/
│       ├── openarmx_head_description/
│       └── openarmx_integrated_description/
├── .gitignore
├── .gitmodules
├── LICENSE
└── README.md
```

## Development Roadmap

- [x] Development environment setup
- [x] OpenFleX description integration
- [x] URDF/Xacro validation
- [x] RViz2 visualization
- [x] Gazebo integration
- [ ] Physics and collision validation
- [ ] Joint controllers
- [ ] Mobile base control
- [ ] Sensor simulation
- [ ] Multi-robot simulation
- [ ] Research Work environment

## References

- [Foxtech Robotics](https://www.foxtechrobotics.com/)
- [OpenFleX](https://github.com/OpenFleX-Wheeled-Humanoid)
- [ROS 2 Humble](https://docs.ros.org/en/humble/)
- [Gazebo Fortress](https://gazebosim.org/docs/fortress/)

## License

See the [LICENSE](LICENSE) file for details.

Third-party components retain their respective licenses.
