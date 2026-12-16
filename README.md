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

The project provides a simulation platform for the future development and validation of robotic maintenance tasks, with focus on electrical maintenance (power outlets, switchgear and high-voltage lines).

The robot is simulated in Gazebo Fortress with `ros2_control`: swerve mobile base, lift, two 7-DoF arms with grippers and a pan/tilt head, keyboard teleoperation, wheel odometry fused with the IMU, an IMU, a lidar and two RGB-D cameras. A factory hall with an electrical wall and a high-voltage training bay is provided as the default environment.

> The model comes from the public OpenFleX description. Masses, limits and sensors were not checked against the commercial Agility A2 Flex Ultra; confirm them before quantitative studies.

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

Install dependencies (`ros2_control`, `gz_ros2_control`, `ros_gz`, ...). `trimesh` is not packaged for Ubuntu 22.04; install it with pip, in the version used in development:

```bash
source /opt/ros/humble/setup.bash

pip3 install --user "trimesh==4.12.2"
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

rosdep reports a few keys it cannot resolve (`openarmx_battery_monitor`, `openarmx_joint_slider_panel`, `openarmx_ik_control_panel`, `swerve_base_panel`). They are vendor RViz panels that are not public and are not needed for the simulation.

Alternatively, use the Docker image or the VS Code dev container, see [Docker](#docker).

Build the workspace:

```bash
colcon build --symlink-install
source install/setup.bash
```

> After every build, run `source install/setup.bash` again in each terminal you use (or open new terminals).

## Docker

A container with Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress and all dependencies, for machines with a different setup. Clone the repository with its submodules and Git LFS files first (see [Installation](#installation)), then build from the repository root:

```bash
docker build -f docker/Dockerfile -t agility_sim .
```

Run it with GUI access (X11; Intel/AMD GPU through `/dev/dri`, NVIDIA if the NVIDIA container toolkit is installed):

```bash
docker/run.sh                                                         # shell in the container
docker/run.sh ros2 launch agility_gazebo simulation.launch.py rviz:=true
docker/run.sh ros2 run agility_gazebo validate_sim.py
```

The workspace inside the image is already built and sourced.

GPU: without the [NVIDIA container toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/), Gazebo renders on the Intel/AMD GPU. On hybrid laptops (Intel + NVIDIA), the container entrypoint hides the NVIDIA device inside the container, because the container has no NVIDIA libraries and rendering would fail on it. With the toolkit installed, `run.sh` passes the NVIDIA GPU (`--gpus all`) and uses it. Rendering sensors are slower on an integrated GPU: the validation ran at about 0.4x real time in the container on the Intel GPU, against about 0.75x on the host with NVIDIA. The container shares the host network, so ROS 2 commands on the host see its topics when both use the same `ROS_DOMAIN_ID` (`run.sh` passes the host's value).

**VS Code dev container**: with the Dev Containers extension, open the repository and choose *Reopen in Container*. The repository is mounted (edits are made on the host files) and built into `build_container/` and `install_container/`, so the host's `build/` and `install/` stay untouched. The container uses the `dev` stage of the same Dockerfile.

## Quick Start

In every terminal, start with `cd agility_ws && source install/setup.bash`.

```bash
# Terminal 1: simulation, with RViz2 showing the robot, the lidar and the cameras
ros2 launch agility_gazebo simulation.launch.py rviz:=true
```

Wait for the robot to appear and press **Play** in Gazebo. The simulation opens paused; the controllers are activated and the sensors publish once it is running.

```bash
# Terminal 2: keyboard teleoperation
ros2 run agility_control agility_teleop.py
```

| Keys | Action |
|---|---|
| `w` / `s`, `a` / `d`, `q` / `e` | Base: forward/back, left/right, turn (hold the key) |
| `space` | Stop the base |
| `+` / `-` | Base speed |
| `r` / `f` | Lift up / down |
| `i` / `k`, `j` / `l` | Head pitch, head yaw |
| `z` / `x` | Open/close left / right gripper |
| `h` | Help |

Stop the simulation with **Ctrl+C** in its terminal (or close the Gazebo window). Do not use Ctrl+Z: it only suspends the processes, which keep running in the background.

## Validation

Check the whole simulation (about 2 minutes, no window):

```bash
ros2 run agility_gazebo validate_sim.py                  # factory world
ros2 run agility_gazebo validate_sim.py --world empty
ros2 run agility_gazebo validate_sim.py --no-launch      # an already running simulation
ros2 run agility_gazebo validate_sim.py --nav            # also localization and Nav2 (about 5 minutes)
ros2 run agility_gazebo validate_sim.py --no-cameras     # without the RGB-D cameras (faster, no GPU needed)
```

It starts its own headless simulation in an isolated ROS domain and Gazebo partition (an open simulation is not affected), then checks:

- all controllers active;
- every enabled sensor: rate, frame, size, intrinsics, IMU gravity and orientation, lidar ground height, camera depth;
- lift, head, both arms (holding at rest and following a trajectory) and grippers (open/close cycles);
- the base: forward and sideways speed (ground truth from Gazebo), rotation (IMU gyro), no tipping when reversing;
- the odometry: wheel odometry and EKF topics and TF, 1 m forward and a 90° turn against the ground truth (the wheel odometry turn error is reported for information);
- with `--nav`: Nav2 active, localization in the saved map against the ground truth, and two Nav2 goals (`wall_outlets`, then `home`) reached within 0.20 m and 8° of the goal, measured with the ground truth.

It prints a report and exits with a non-zero code if a check fails. Expected controllers and sensors are read from `controllers.yaml` and `sensors.yaml`, so new entries are checked automatically. Run it before pushing changes.

**Continuous integration**: `.github/workflows/validate.yml` runs `validate_sim.py --no-cameras --nav` in the Docker image on every pull request and push to `main`. GitHub runners have no GPU, so Gazebo renders the lidar in software, and the cameras are left out. Check the result in the *Actions* tab of the repository, or on the pull request.

## Robot Visualization

Inspect the robot model in RViz2, without simulation:

```bash
ros2 launch agility_description display.launch.py
```

The Joint State Publisher GUI moves each joint independently. To see the simulated robot and its sensors instead, use `rviz:=true` in the simulation launch (configuration in `agility_gazebo/rviz/simulation.rviz`, fixed frame `odom`, so the robot moves in the view).

## Gazebo Simulation

### Launch arguments

```bash
ros2 launch agility_gazebo simulation.launch.py world:=factory collision:=simple
```

| Argument | Default | Description |
|---|---|---|
| `world` | `factory` | `factory` (electrical maintenance hall) or `empty` (ground plane only) |
| `collision` | `simple` | `simple`: boxes/cylinders fitted to the collision meshes (near real time); `mesh`: original meshes (accurate contact, several times slower) |
| `robot_name` | `agility_01` | Model name in Gazebo |
| `x`, `y`, `z` | `0.0`, `0.0`, `0.2` | Spawn position |
| `yaw` | `0.0` | Spawn heading (rad) |
| `rviz` | `false` | Open RViz2 with the robot model, the lidar point cloud and the camera images |
| `ekf` | `true` | Fuse wheel odometry and IMU gyro (`robot_localization`): `/odometry/filtered` and the TF `odom -> base_link`; `false`: TF from the wheel odometry |
| `slam` | `none` | 2D lidar SLAM with `slam_toolbox`: `mapping` builds a new map, `localization` localizes in a saved map. Publishes `map -> odom`, see [Mapping and localization](#mapping-and-localization) |
| `nav` | `false` | Nav2 navigation: goals from RViz *2D Goal Pose* or `go_to.py`. Uses `slam:=localization` unless `slam` is set, see [Navigation](#navigation-nav2) |
| `map` | (empty) | Saved map for `slam:=localization`, path without extension. Default: `agility_navigation/maps/<world>` |
| `ground_truth_tf` | `false` | Publish `world -> odom` (`world -> map` with `slam`) so the Gazebo ground truth shows in RViz next to the robot's estimate (visualization only, see [Odometry](#odometry)) |
| `cameras` | `true` | Simulate the RGB-D cameras; `false` leaves them out, for a faster simulation when they are not needed (navigation, control) |
| `camera_points` | `false` | Publish `/d435/points` and `/head_camera/points`, built from the depth images (costs CPU) |
| `headless` | `false` | Run the Gazebo server without the GUI (sensors still render) |
| `run` | `false` | Start the simulation running instead of paused |

### Simulation pipeline

The vendor Xacro files are not modified. The launch file generates a simulation model on every run:

1. Xacro to URDF.
2. `agility_gazebo/scripts/prepare_urdf.py`
   - adds the missing head inertias (from the OpenFleX MuJoCo model);
   - moves joint limits that coincide with the rest position slightly away from it (fingers and arm joint 4), see [Known limitations](#known-limitations);
   - removes the real hardware interfaces;
   - resolves mesh paths and bakes negative (mirrored) collision mesh scales;
   - replaces collision meshes by fitted primitives, and the wheels by the tire cylinder of the swerve description (`collision:=simple`).
3. `agility_control/scripts/add_sim_control.py` adds the simulated `ros2_control` interface and the `gz_ros2_control` plugin, from `agility_control/config/controllers.yaml`.
4. `agility_gazebo/scripts/add_sim_sensors.py` adds the sensors of `agility_gazebo/config/sensors.yaml`.
5. URDF to SDF conversion and validation, then the robot is spawned.

### Controllers

| Controller | Type | Joints | Command topic |
|---|---|---|---|
| `joint_state_broadcaster` | Joint state broadcaster | all | publishes `/joint_states` |
| `head_controller` | Forward position | pitch, yaw | `/head_controller/commands` |
| `lift_controller` | Forward position | `lift_joint` | `/lift_controller/commands` |
| `left_arm_controller` | Joint trajectory | `openarmx_left_joint1..7` | `/left_arm_controller/joint_trajectory` |
| `right_arm_controller` | Joint trajectory | `openarmx_right_joint1..7` | `/right_arm_controller/joint_trajectory` |
| `left_gripper_controller` | Forward position | `finger_joint1`, `finger_joint2` | `/left_gripper_controller/commands` |
| `right_gripper_controller` | Forward position | `finger_joint1`, `finger_joint2` | `/right_gripper_controller/commands` |
| `steering_controller` | Forward position | 4 steering joints | driven by `swerve_kinematics` |
| `wheel_controller` | Forward velocity | 4 wheels | driven by `swerve_kinematics` |

Examples:

```bash
# Drive the base (vx, vy in m/s, wz in rad/s); stops 0.5 s after the last message
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'

# Lift (m, -0.75 to 0.40) and head ([pitch, yaw] in rad)
ros2 topic pub --once /lift_controller/commands std_msgs/msg/Float64MultiArray '{data: [0.2]}'
ros2 topic pub --once /head_controller/commands std_msgs/msg/Float64MultiArray '{data: [0.2, 0.5]}'

# Gripper: one value per finger, 0.0 (closed) to 0.044 m
ros2 topic pub --once /left_gripper_controller/commands std_msgs/msg/Float64MultiArray '{data: [0.04, 0.04]}'

# Arm trajectory
ros2 topic pub --once /left_arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [openarmx_left_joint1, openarmx_left_joint2, openarmx_left_joint3, openarmx_left_joint4,
                  openarmx_left_joint5, openarmx_left_joint6, openarmx_left_joint7],
    points: [{positions: [-0.5, -0.5, 0.3, 0.8, 0.3, 0.2, 0.3], time_from_start: {sec: 3}}]}"
```

`swerve_kinematics` (C++) converts `/cmd_vel` into steering angles and wheel speeds and limits the acceleration to 1.0 m/s² and 2.0 rad/s². The center of mass is about 0.53 m above the ground, and braking harder than about 3 m/s² tips the robot forward. Each wheel speed is scaled by the cosine of its steering error, so a wheel only pushes once it points in the commanded direction. The same node publishes the wheel odometry (next section).

### Odometry

| Topic | Frames | Source |
|---|---|---|
| `/odometry/filtered` (`nav_msgs/Odometry`), TF `odom -> base_link` | `odom` -> `base_link` | EKF (`robot_localization`): wheel odometry + IMU gyro, 50 Hz |
| `/odom` (`nav_msgs/Odometry`) | `odom` -> `base_link` | Wheel odometry from `swerve_kinematics`, 100 Hz (publishes the TF with `ekf:=false`) |
| `/ground_truth/odom` (`nav_msgs/Odometry`), no TF | `world` -> `base_link` | Exact pose from Gazebo, 50 Hz |

The wheel odometry integrates the base twist fitted to the four wheel velocities (steering angles and wheel speeds from `/joint_states`), as on the real robot. It starts at the spawn pose. Like real wheel odometry it drifts: in-place turns are over-counted by about 6 to 8% (tire scrub), and it cannot see base motion that the wheels do not measure, such as the small yaw caused by steering all wheels at once. The EKF (`agility_control/config/ekf.yaml`) fuses the wheel velocities (vx, vy) with the IMU yaw rate, which replaces the wheel yaw rate and corrects both effects. It does not fuse the IMU absolute orientation: in simulation it is perfect, which would make localization unrealistically good compared with the real robot.

| Maneuver | Wheel odometry | EKF | Ground truth |
|---|---|---|---|
| 1 m sideways (yaw caused by steering) | 0.0° | -2.6° | -2.5° |
| 90° turn in place | 96.2° | 90.7° | 90.7° |
| Error after 2 m forward, 1 m sideways, two 90° turns | 27.5 cm, 15.8° | 1.4 cm, 0.1° | — |

The ground truth is a reference to measure that drift or to evaluate localization algorithms. Do not use it as an input of a method meant for the real robot. It is configured in `sensors.yaml` (`ground_truth`).

TF tree: `odom -> base_link -> ...` (robot links, from `robot_state_publisher`). With `slam:=mapping` or `slam:=localization`, `slam_toolbox` adds `map -> odom` on top, see [Mapping and localization](#mapping-and-localization).

**Compare in RViz**: `rviz:=true ground_truth_tf:=true` shows the trails of the EKF (green), the wheel odometry (orange) and the ground truth (white). `ground_truth_tf` publishes a static `world -> odom` (`world -> map` when SLAM runs), computed once after the robot settles, so the trails start together. It is for visualization only.

### Mapping and localization

2D SLAM with [`slam_toolbox`](https://github.com/SteveMacenski/slam_toolbox), in the `agility_navigation` package:

1. `pointcloud_to_laserscan` turns the MID360 point cloud into a 360° `/scan` in `base_link`. It keeps points from 0.22 to 2.17 m above the floor and drops anything within 0.5 m of the base center (the robot's own body). The lidar is tilted 30° forward, so the area right behind the robot is only seen beyond about 4 m.
2. `slam_toolbox` matches the scans to build `/map` (5 cm cells) and publishes `map -> odom`. This corrects the drift of the odometry (EKF), which keeps publishing `odom -> base_link`.

**Build a map** (drive with the teleop, or along the fixed route of `drive_route.py`):

```bash
# Terminal 1
ros2 launch agility_gazebo simulation.launch.py slam:=mapping rviz:=true

# Terminal 2: drive around (teleop), or let the robot follow a route of the factory
ros2 run agility_control agility_teleop.py
ros2 run agility_navigation drive_route.py

# Terminal 2, from the workspace root: save to src/agility_navigation/maps/factory.*
ros2 run agility_navigation save_map.py
colcon build --packages-select agility_navigation
```

`save_map.py` writes the pose graph (`.posegraph`, `.data`) used by `slam:=localization`, and an occupancy grid image (`.yaml`, `.pgm`) for Nav2. Use `--name <name>` or `--output <path>` for another map.

**Localize in a saved map** (`maps/factory` comes with the repository):

```bash
ros2 launch agility_gazebo simulation.launch.py slam:=localization rviz:=true
```

The `map` frame is the pose where mapping started. `maps/factory` was built from the default spawn pose, so there `map` equals the Gazebo world frame, and the `x`, `y`, `yaw` launch arguments give the initial pose in the map as well. In RViz the fixed frame becomes `map`. The map is shown in gray and the 2D scan in red.

`drive_route.py` also measures the error of `map -> base_link` (SLAM) and `odom -> base_link` (EKF) against the ground truth along the route (simulation only, it uses the ground truth to steer):

| Run (factory route, about 45 m, 9 waypoints) | SLAM `map -> base_link`, final / max | EKF `odom -> base_link`, final / max |
|---|---|---|
| `slam:=mapping`, start at the origin | 1.1 cm, 0.2° / 9.2 cm, 0.3° | 5.9 cm, 0.0° / 6.1 cm, 0.2° |
| `slam:=localization`, start at the origin | 2.0 cm, 0.3° / 7.9 cm, 2.9° | 9.6 cm, 0.2° / 10.2 cm, 0.2° |
| `slam:=localization x:=-5 y:=2 yaw:=1.5708` | 0.7 cm, 0.3° / 8.5 cm, 0.4° | (odom starts at the spawn pose) |
| `slam:=localization`, start at the origin, **gyro bias** (current default) | 1.6 cm, 0.5° / 8.8 cm, 0.8° | 86.3 cm, 12.1° / 182.4 cm, 12.1° |

The first three runs used an ideal gyro, so the odometry stayed within 10 cm. The last one uses the gyro bias of `sensors.yaml` (see [Sensors](#sensors)), as on the real robot: the EKF yaw drifts by 12° and the odometry ends almost 1 m off, while the SLAM error stays within centimeters, bounded by the map. The bias is drawn at each start, so the odometry drift changes from run to run.

### Navigation (Nav2)

Autonomous navigation in the saved map with [Nav2](https://docs.nav2.org/) (`agility_navigation/config/nav2.yaml`). `nav:=true` also starts the localization (`slam:=localization`) unless `slam` is set, e.g. `slam:=mapping` to navigate while mapping.

```bash
# Terminal 1: wait for "Managed nodes are active"
ros2 launch agility_gazebo simulation.launch.py nav:=true rviz:=true run:=true

# Terminal 2: named places of config/places.yaml, visited in order
ros2 run agility_navigation go_to.py --list
ros2 run agility_navigation go_to.py electrical_cabinets transformer home
ros2 run agility_navigation go_to.py --pose 2.0 -1.0 0.0     # x y yaw in the map
```

Or use **2D Goal Pose** in the RViz toolbar: click the destination and drag to set the heading. RViz shows the planned path (blue), the robot footprint (cyan) and the local costmap. The global costmap is in the display list, disabled by default. **2D Pose Estimate** resets the localization if the robot is lost.

| Component | Choice |
|---|---|
| Planner | NavFn (Dijkstra) on the global costmap: saved map + `/scan`, 0.7 m inflation |
| Controller | MPPI, `Omni` motion model (vx, vy, wz): up to 0.5 m/s forward, 0.35 m/s backward, 0.15 m/s sideways, 1.0 rad/s |
| Velocity | `controller_server -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel -> swerve_kinematics` (accel. 0.8 m/s², 1.5 rad/s²) |
| Footprint | 0.68 x 0.70 m rectangle (x -0.30..0.38, y ±0.35 in `base_link`), wheels steered 90° and D435 included |
| Recoveries | Default Nav2 behavior tree: clear costmaps, spin, wait, back up |

The base is holonomic, but the controller is tuned to drive forward. The tilted MID360 sees well in front of the robot and is blind behind it within about 4 m, and `PreferForwardCritic` only penalizes reversing. Sideways speed is therefore limited to small corrections and the final approach, and `PathAngleCritic` turns the front toward the path. Over `go_to.py electrical_cabinets transformer home` (about 45 m), 4% of the velocity commands were mostly sideways. The robot averaged about 0.4 m/s in simulation time and stopped 2.4 cm and 5° from the home pose (goal tolerance 0.10 m, 0.10 rad). The legs took 24, 50 and 34 s of simulation time, which at the 0.5x real-time factor of a headless run is twice that in wall time.

The footprint covers the arms in their rest pose only: an arm reaching outside of it is not checked against obstacles.

### Worlds

**`factory`**: 30 x 20 m factory hall. The robot spawns in the main aisle, facing +x.

- **Electrical wall** (north): three switchgear cabinets, wall outlets (NBR 14136) at 0.4 m and 1.1 m, industrial sockets (IEC 60309), cable tray.
- **High-voltage training bay** (east, fenced, gate on the west side): two poles with crossarms and insulator strings, three-phase conductors at 1.9 m (the grippers reach about 2.1 m with the lift raised), distribution transformer.
- **Industrial area** (west): pallet racks, pallets and a conveyor.

The environment models are in `agility_gazebo/models` and can be reused in other worlds (`model://wall_outlet`, `model://hv_pole`, ...). The high-voltage bay is a reachable-height training mock-up, not a representation of a real line.

**`empty`**: ground plane only, for quick tests.

### Sensors

| Sensor | Frame | Topic | Rate |
|---|---|---|---|
| IMU (Livox MID360 internal IMU) | `imu_link` | `/imu/data` (`sensor_msgs/Imu`) | 200 Hz |
| Lidar (Livox MID360) | `livox_frame` | `/mid360/points` (`sensor_msgs/PointCloud2`) | 10 Hz |
| RGB-D camera (Intel RealSense D435, front of the base) | `d435_color_optical_frame` | `/d435/color/image_raw`, `/d435/color/camera_info`, `/d435/depth/image_raw` | 15 Hz |
| RGB-D camera (Orbbec Femto Bolt, head) | `head_camera_optical_frame` | `/head_camera/color/image_raw`, `/head_camera/color/camera_info`, `/head_camera/depth/image_raw` | 15 Hz |

Sensors are configured in `agility_gazebo/config/sensors.yaml` and bridged to ROS through `agility_gazebo/config/ros_gz_bridge.yaml`. The IMU is mounted with the lidar (roll -30°, yaw -90° from `base_link`), so at rest gravity shows on two of its axes. Use TF to express the data in `base_link`. The orientation is reported in a world-fixed ENU frame.

The IMU noise follows a MEMS IMU of the TDK ICM-40609 class. On top of white noise, each gyro axis has a constant bias drawn at startup (standard deviation 0.001 rad/s, about 3.4°/min, the residual after the usual calibration at rest) and a slow variation (about 4°/h). The accelerometer has a 0.02 m/s² bias. The gyro bias makes the EKF yaw drift slowly, as on the real robot; localization (SLAM) corrects it. `validate_sim.py` reports the bias measured at rest. Set the `*_bias_*` values in `sensors.yaml` to 0 for an ideal sensor.

The lidar covers the MID360 field of view (360° horizontal, -7° to +52° vertical, 0.1 to 40 m, 2 cm noise) with a regular grid of 900 x 32 rays (28 800 points per cloud, fields `x y z intensity ring`). The real sensor uses a non-repetitive pattern. It is mounted tilted like the IMU, and part of the cloud hits the robot's own body, as on the real robot. The lidar is a GPU (rendering) sensor: it sees the visual geometry, and with `headless:=true` Gazebo renders without a window (EGL). Edit `config/sensors.yaml` to change the resolution, or set `enabled: false` to save CPU/GPU. The point cloud is shown by `rviz:=true`; in your own RViz2 use the fixed frame `odom` (or `base_link`) and run it on simulation time (`use_sim_time`).

The cameras publish color images (`rgb8`), depth images (`32FC1`, meters) and camera info, all in their optical frames.

| Camera | Simulated resolution | Horizontal FOV | Depth range |
|---|---|---|---|
| D435 | 640 x 480 | 69° | 0.2 to 10 m |
| Femto Bolt | 640 x 360 | 80° | 0.25 to 5.5 m |

The real sensors go up to 1920 x 1080 (D435) and 3840 x 2160 (Femto Bolt). The head camera follows the head pitch and yaw. The vendor URDF only has a mesh for it, so its frames (`head_camera_link`, `head_camera_optical_frame`) are added to the simulation model from the `frames:` section of `sensors.yaml`. Camera point clouds are off by default: `camera_points:=true` builds them with `depth_image_proc` (topics `/<camera>/points`, best-effort QoS).

The cameras and the lidar are rendering sensors, the most expensive part of the simulation. With all sensors enabled the simulation ran at about 0.7x real time on the development laptop (headless). Lower `width`, `height` or `update_rate`, or set `enabled: false` in `sensors.yaml`, to trade sensor detail for speed. `cameras:=false` leaves both cameras out for one launch, e.g. for navigation work.

### Local communication

`source install/setup.bash` selects CycloneDDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`) and sets `CYCLONEDDS_URI` to `agility_gazebo/config/cyclonedds_localhost.xml`, which keeps ROS 2 traffic on this machine. Without it, DDS uses the network interface (e.g. Wi-Fi), and an IP change or a shared network breaks or pollutes the communication. `ROS_LOCALHOST_ONLY` is not used because Humble resets it to 0 every time `setup.bash` is sourced. A `RMW_IMPLEMENTATION` or `CYCLONEDDS_URI` that you set yourself takes precedence.

### Troubleshooting

- **`ros2 topic list` hangs or shows no simulation topics**: the ROS 2 daemon was started by a terminal without the local DDS configuration. Run `ros2 daemon stop`; the next `ros2` command starts a new daemon with the current terminal's environment. `--no-daemon` bypasses it (e.g. `ros2 topic list --no-daemon`).
- **The teleop or `ros2` commands do not see the simulation**: both terminals must have run `source install/setup.bash` after the last build (same `CYCLONEDDS_URI` and `ROS_DOMAIN_ID`). The launch file warns if `CYCLONEDDS_URI` is not set.
- **Nav2 `lifecycle_manager` dies with `libdiagnostic_updater.so: cannot open shared object file`**: the installed `ros-humble-diagnostic-updater` is older than the one Nav2 was built against. Run `sudo apt install --only-upgrade ros-humble-diagnostic-updater`, or `sudo apt update && sudo apt upgrade` to bring all ROS packages to the same release.
- **"Gazebo is already running"**: a previous simulation is still alive (e.g. suspended with Ctrl+Z). Stop it with the `kill` command printed by the launch file.

## Known limitations

- **IMU linear acceleration**: orientation, angular velocity and gravity are correct, but accelerations caused by the robot's motion are mostly missing. DART applies contact (wheel traction) and velocity-servo effects as impulses, which the reported body acceleration does not include.
- **Physics step (2 ms)**: the physics step is 2 ms and the controllers run at 100 Hz. With a 1 ms step the robot alone needs about 1.1 ms of CPU time per step.
- **Joint limits at rest**: DART can freeze a joint that settles a hair past a limit, because the limit constraint overrides the velocity servo. Limits equal to the rest position (fingers, arm joint 4) are moved by 1 mm / 0.01 rad in the simulation model only.
- **Base rotation**: in-place rotation runs about 8% below the command (scrub of the 60 mm tires); translation matches the command. Steering all wheels at once yaws the base slightly (up to about 3° for a 90° steering change), which the wheel odometry does not see. The EKF (default) corrects both with the IMU gyro.
- **Collisions**: with `collision:=simple`, the hand and finger boxes are loose (several times the mesh volume). Refine them before grasping tasks. Self-collision is disabled.
- **Lidar pattern**: regular scan lines instead of the MID360 non-repetitive pattern. No Livox custom message: use the standard `PointCloud2`.
- **Cameras**: one field of view for color and depth (the D435 depth FOV is 87° on the real sensor), no lens distortion or depth noise model. The Gazebo point cloud is not used because Gazebo labels it with the optical frame while computing it in the link frame. `camera_points:=true` rebuilds it correctly from depth.

## Project Structure

```text
agility_ws/
├── src/
│   ├── agility_description/      # RViz2 visualization launch
│   ├── agility_gazebo/           # simulation: launch, worlds, models, model preparation, sensors
│   │   ├── config/               # sensors, ROS-Gazebo bridge, local DDS configuration
│   │   ├── launch/               # simulation.launch.py, gazebo.launch.py
│   │   ├── models/               # factory and electrical maintenance models
│   │   ├── rviz/                 # simulation.rviz
│   │   ├── scripts/              # prepare_urdf.py, add_sim_sensors.py, validate_sim.py
│   │   └── worlds/               # factory.sdf, empty.sdf
│   ├── agility_control/          # ros2_control configuration, swerve kinematics, teleop, EKF
│   │   ├── config/               # controllers.yaml, ekf.yaml
│   │   ├── scripts/              # add_sim_control.py, agility_teleop.py
│   │   └── src/                  # swerve_kinematics.cpp
│   ├── agility_navigation/       # 2D SLAM, localization (slam_toolbox) and navigation (Nav2)
│   │   ├── config/               # scan, slam_toolbox, nav2.yaml, places.yaml
│   │   ├── launch/               # slam.launch.py, navigation.launch.py
│   │   ├── maps/                 # saved maps (factory)
│   │   └── scripts/              # save_map.py, drive_route.py, go_to.py
│   └── openflex/                 # OpenFleX descriptions (submodules, unmodified)
│       ├── base_model_interface_layer/
│       ├── lift_slide_description/
│       ├── openarmx_description/
│       ├── openarmx_head_description/
│       └── openarmx_integrated_description/
├── docker/                       # Dockerfile, entrypoint.sh, run.sh
├── .github/workflows/            # CI: validate.yml (validation in Docker)
├── .devcontainer/                # VS Code dev container
├── docs/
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
- [x] Basic physics validation (stability, tipping, simplified collisions)
- [x] Joint controllers (head, lift, arms, grippers)
- [x] Mobile base control (swerve kinematics from `/cmd_vel`)
- [x] Keyboard teleoperation
- [x] Factory / electrical maintenance environment
- [x] Sensor simulation
  - [x] IMU
  - [x] Lidar (Livox MID360)
  - [x] RGB-D cameras (RealSense D435, Orbbec Femto Bolt)
- [x] Odometry (wheel odometry + IMU EKF)
- [x] 2D mapping and localization (slam_toolbox)
- [x] Autonomous navigation (Nav2)
- [ ] Manipulation-grade hand and finger collisions
- [ ] Multi-robot simulation
- [ ] Research work environment

## References

- [Foxtech Robotics](https://www.foxtechrobotics.com/)
- [OpenFleX](https://github.com/OpenFleX-Wheeled-Humanoid)
- [ROS 2 Humble](https://docs.ros.org/en/humble/)
- [Gazebo Fortress](https://gazebosim.org/docs/fortress/)
- [gz_ros2_control](https://github.com/ros-controls/gz_ros2_control)

## License

See the [LICENSE](LICENSE) file for details.

Third-party components retain their respective licenses.
