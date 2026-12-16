#!/usr/bin/env python3
"""
End-to-end validation of the Agility simulation.

By default it starts its own headless simulation in an isolated ROS domain
and Gazebo partition (it does not interfere with a simulation you have open),
runs every check, prints a report and exits with a non-zero code if any check
fails. Takes about 3 to 4 minutes.

    ros2 run agility_gazebo validate_sim.py
    ros2 run agility_gazebo validate_sim.py --world empty
    ros2 run agility_gazebo validate_sim.py --no-launch   # running simulation
    ros2 run agility_gazebo validate_sim.py --nav         # + localization, Nav2
    ros2 run agility_gazebo validate_sim.py --no-cameras  # faster, no GPU needed

Expected controllers and sensors come from agility_control/config/
controllers.yaml and agility_gazebo/config/sensors.yaml, so new entries are
checked without editing this script (sensor types it knows: imu, gpu_lidar,
rgbd_camera). The robot must start at rest; the base checks drive it around.
"""

import argparse
import math
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
import uuid

from pathlib import Path

import numpy as np
import yaml

from ament_index_python.packages import get_package_share_directory


WORLD_NAME = 'agility_world'    # world name inside every SDF world
MODEL_NAME = 'agility_01'       # robot_name default of simulation.launch.py
WHEEL_RADIUS = 0.075            # m, swerve_description chassis config


# --------------------------------------------------------------------------
# report

class Report:

    def __init__(self):
        self.rows = []

    def add(self, name, ok, detail):
        status = {True: 'OK', False: 'FAIL', None: 'INFO'}[ok]
        self.rows.append((name, status, detail))
        print(f'  [{status:4s}] {name}: {detail}', flush=True)

    def failed(self):
        return [r for r in self.rows if r[1] == 'FAIL']

    def print_summary(self):
        width = max(len(r[0]) for r in self.rows)
        print('\n' + '=' * 78)
        print('VALIDATION SUMMARY')
        print('=' * 78)
        for name, status, detail in self.rows:
            print(f'{status:4s}  {name:{width}s}  {detail}')
        print('=' * 78)
        failed = self.failed()
        checks = sum(1 for r in self.rows if r[1] != 'INFO')
        print(f'{checks - len(failed)}/{checks} checks passed'
              + (f', {len(failed)} FAILED' if failed else ''))


# --------------------------------------------------------------------------
# Gazebo helpers (ign CLI, run with the simulation's partition)

def ign_echo(topic, timeout=20.0):
    try:
        return subprocess.run(
            ['ign', 'topic', '-e', '-t', topic, '-n', '1'],
            capture_output=True, text=True, timeout=timeout
        ).stdout
    except subprocess.TimeoutExpired:
        return ''


def model_pose():
    """Ground-truth (x, y, yaw, sim_time) of the robot from Gazebo."""

    out = ign_echo(f'/world/{WORLD_NAME}/pose/info')

    stamp = re.search(r'stamp \{\s*sec: (\d+)(?:\s*nsec: (\d+))?', out)
    sim_time = (int(stamp.group(1)) + int(stamp.group(2) or 0) * 1e-9
                if stamp else float('nan'))

    block = out.split(f'name: "{MODEL_NAME}"', 1)[1]
    position = re.search(r'position \{(.*?)\}', block, re.S).group(1)
    orientation = re.search(r'orientation \{(.*?)\}', block, re.S).group(1)

    def value(text, key):
        match = re.search(rf'\b{key}: (\S+)', text)
        return float(match.group(1)) if match else 0.0

    qx, qy, qz, qw = (value(orientation, k) for k in 'xyzw')
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))

    return value(position, 'x'), value(position, 'y'), yaw, sim_time


def real_time_factor():
    values = []
    for _ in range(5):
        match = re.search(r'real_time_factor: (\S+)',
                          ign_echo(f'/world/{WORLD_NAME}/stats'))
        if match:
            values.append(float(match.group(1)))
    return float(np.mean(values)) if values else float('nan')


# --------------------------------------------------------------------------
# simulation process

def start_simulation(world, log_path, nav, cameras):
    command = [
        'ros2', 'launch', 'agility_gazebo', 'simulation.launch.py',
        'headless:=true', 'run:=true', f'world:={world}',
        f'nav:={str(nav).lower()}', f'cameras:={str(cameras).lower()}'
    ]
    log = open(log_path, 'w')
    return subprocess.Popen(
        command, stdout=log, stderr=subprocess.STDOUT,
        start_new_session=True
    )


def stop_simulation(process):
    if process is None or process.poll() is not None:
        return
    # Ctrl+C equivalent: the launch file stops Gazebo on shutdown
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=40)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)


# --------------------------------------------------------------------------
# math

def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def angle_between(a, b):
    """Angle (deg) of the rotation taking matrix a to matrix b."""
    cosine = (np.trace(a.T @ b) - 1) / 2
    return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def rate(messages):
    if len(messages) < 3:
        return 0.0
    span = stamp(messages[-1]) - stamp(messages[0])
    return (len(messages) - 1) / span if span > 0 else 0.0


# --------------------------------------------------------------------------
# checks (import rclpy only after the ROS environment is final)

def run_checks(report, controllers_cfg, sensors_cfg, ready_timeout,
               nav_places=None):

    import rclpy
    import tf2_ros

    from controller_manager_msgs.srv import ListControllers
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Float64MultiArray
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from builtin_interfaces.msg import Duration

    rclpy.init()
    node = Node('validate_sim')

    joints = {}
    buffers = {}
    sim_clock = [0.0]   # simulation time, from /joint_states stamps

    def keep(key, limit=400):
        buffers[key] = []

        def callback(msg):
            buffers[key].append(msg)
            del buffers[key][:-limit]
        return callback

    def on_joint_states(msg):
        joints.update(zip(msg.name, msg.position))
        sim_clock[0] = stamp(msg)

    # /joint_states (100 Hz) doubles as simulation clock: subscribing to
    # /clock from Python costs ~30 % of a CPU core
    node.create_subscription(JointState, '/joint_states', on_joint_states, 10)

    sensors = {
        name: cfg for name, cfg in sensors_cfg.items()
        if name != 'frames' and cfg.get('enabled', True)
    }

    # Wheel odometry from swerve_kinematics (always on) and the EKF
    # (launch argument ekf, default true)
    node.create_subscription(Odometry, '/odom', keep('odom', 400), 50)
    buffers['ekf'] = []

    def keep_ekf(msg):
        buffers['ekf'].append(msg)
        del buffers['ekf'][:-400]

    node.create_subscription(
        Odometry, '/odometry/filtered', keep_ekf, 50)

    for name, cfg in sensors.items():
        if cfg['type'] == 'ground_truth_odometry':
            node.create_subscription(
                Odometry, cfg['topic'], keep(name, 200), 50)
        elif cfg['type'] == 'imu':
            node.create_subscription(Imu, cfg['topic'], keep(name, 2000), 50)
        elif cfg['type'] == 'gpu_lidar':
            # The bridge maps <topic>/points to /mid360/points style names:
            # take the ROS name from the topic prefix's sensor (see bridge)
            node.create_subscription(
                PointCloud2, lidar_topic(cfg), keep(name, 20), 5)
        elif cfg['type'] == 'rgbd_camera':
            prefix = cfg['topic']
            node.create_subscription(
                Image, f'{prefix}/color/image_raw', keep(f'{name}/color', 50), 5)
            node.create_subscription(
                Image, f'{prefix}/depth/image_raw', keep(f'{name}/depth', 10), 5)
            node.create_subscription(
                CameraInfo, f'{prefix}/color/camera_info',
                keep(f'{name}/info', 5), 5)

    tf_buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf_buffer, node)

    publisher = {}

    def publish(topic, msg_type, msg):
        if topic not in publisher:
            publisher[topic] = node.create_publisher(msg_type, topic, 10)
        publisher[topic].publish(msg)

    def spin(seconds, every=None):
        end = time.time() + seconds
        while time.time() < end:
            if every:
                every()
            rclpy.spin_once(node, timeout_sec=0.01)

    def spin_sim(seconds, every=None):
        """Spin for a span of simulation time (independent of the real
        time factor); gives up after a generous wall-clock limit."""
        start = sim_clock[0]
        end = time.time() + 30 * seconds + 30
        while sim_clock[0] - start < seconds and time.time() < end:
            spin(0.02, every)

    def wait_until(condition, timeout, every=None):
        end = time.time() + timeout
        while time.time() < end:
            if condition():
                return True
            spin(0.1, every)
        return condition()

    def transform(target, source):
        return tf_buffer.lookup_transform(
            target, source, rclpy.time.Time()).transform

    def command(topic, values):
        publish(topic, Float64MultiArray, Float64MultiArray(data=values))

    # ------------------------------------------------------- controllers
    print('\nControllers', flush=True)

    expected = [
        name for name, value in controllers_cfg['controller_manager']
        ['ros__parameters'].items() if isinstance(value, dict)
    ]

    client = node.create_client(
        ListControllers, '/controller_manager/list_controllers')

    def active_controllers():
        if not client.wait_for_service(timeout_sec=1.0):
            return set()
        future = client.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        result = future.result()
        if result is None:
            return set()
        return {c.name for c in result.controller if c.state == 'active'}

    active = set()

    def all_active():
        nonlocal active
        active = active_controllers()
        return set(expected) <= active

    ok = wait_until(all_active, ready_timeout)
    missing = sorted(set(expected) - active)
    report.add('controllers active', ok,
               f'{len(set(expected) & active)}/{len(expected)}'
               + (f', missing {missing}' if missing else ''))

    if not ok:
        node.destroy_node()
        rclpy.try_shutdown()
        return

    wait_until(lambda: joints and all(
        buffers.get(k) for k in buffers if k != 'ekf'), 30)
    spin_sim(2.0)   # let the robot settle after spawning

    # ----------------------------------------------------------- sensors
    print('\nSensors (robot at rest)', flush=True)

    ground_z = transform('base_link', 'fl_wheel_link').translation.z \
        - WHEEL_RADIUS

    for name, cfg in sensors.items():

        if cfg['type'] == 'imu':
            msgs = buffers[name][-400:]
            hz = rate(msgs)
            report.add(f'{name} rate', abs(hz - cfg['update_rate'])
                       < 0.1 * cfg['update_rate'],
                       f'{hz:.1f} Hz (sim time), expected {cfg["update_rate"]}')
            frame = msgs[-1].header.frame_id
            report.add(f'{name} frame', frame == cfg['link'], frame)
            acc = np.array([[m.linear_acceleration.x, m.linear_acceleration.y,
                             m.linear_acceleration.z] for m in msgs])
            g = np.linalg.norm(acc.mean(axis=0))
            report.add(f'{name} gravity', abs(g - 9.81) < 0.3,
                       f'|a| = {g:.2f} m/s^2 at rest')
            # base is level and faces +x at rest: IMU orientation (ENU)
            # must equal the mounting rotation of the sensor
            mount = quat_matrix(transform('base_link', cfg['link']).rotation)
            measured = quat_matrix(msgs[-1].orientation)
            error = angle_between(mount, measured)
            report.add(f'{name} orientation', error < 3.0,
                       f'{error:.1f} deg from the mounting rotation')
            gyro = np.array([[m.angular_velocity.x, m.angular_velocity.y,
                              m.angular_velocity.z] for m in msgs]).mean(axis=0)
            report.add(f'{name} gyro bias', None,
                       f'{np.abs(gyro).max():.4f} rad/s at rest (largest '
                       f'axis; configured stddev '
                       f'{cfg.get("angular_velocity_bias_stddev", 0)})')

        elif cfg['type'] == 'gpu_lidar':
            msgs = buffers[name]
            hz = rate(msgs)
            report.add(f'{name} rate', abs(hz - cfg['update_rate'])
                       < 0.15 * cfg['update_rate'],
                       f'{hz:.1f} Hz (sim time), expected {cfg["update_rate"]}')
            cloud = msgs[-1]
            report.add(f'{name} frame', cloud.header.frame_id == cfg['link'],
                       cloud.header.frame_id)
            size = cloud.width * cloud.height
            expected_size = cfg['horizontal_samples'] * cfg['vertical_samples']
            report.add(f'{name} points', size == expected_size,
                       f'{size}, expected {expected_size}')
            floor = cloud_floor(point_cloud2, cloud, transform, ground_z)
            report.add(f'{name} ground', abs(floor - ground_z) < 0.03,
                       f'floor at z = {floor:+.3f} in base_link, '
                       f'expected {ground_z:+.3f}')

        elif cfg['type'] == 'rgbd_camera':
            color = buffers[f'{name}/color']
            hz = rate(color)
            report.add(f'{name} rate', hz > 0.8 * cfg['update_rate'],
                       f'{hz:.1f} Hz (sim time), expected {cfg["update_rate"]}')
            image, depth = color[-1], buffers[f'{name}/depth'][-1]
            info = buffers[f'{name}/info'][-1]
            frames = {image.header.frame_id, depth.header.frame_id,
                      info.header.frame_id}
            report.add(f'{name} frame', frames == {cfg['optical_frame']},
                       ', '.join(sorted(frames)))
            report.add(f'{name} size',
                       (image.width, image.height)
                       == (cfg['width'], cfg['height']),
                       f'{image.width}x{image.height} {image.encoding}')
            fx = cfg['width'] / (
                2 * math.tan(math.radians(cfg['horizontal_fov_deg']) / 2))
            report.add(f'{name} intrinsics', abs(info.k[0] - fx) < 0.01 * fx,
                       f'fx = {info.k[0]:.1f}, expected {fx:.1f}')
            values = np.frombuffer(depth.data, dtype=np.float32)
            valid = np.isfinite(values) & (values > 0)
            report.add(f'{name} depth', valid.mean() > 0.05,
                       f'{100 * valid.mean():.0f}% valid pixels, '
                       f'{depth.encoding}')

    # -------------------------------------------------------- lift, head
    print('\nJoints', flush=True)

    def reach(targets, timeout, every=None):
        def done():
            return all(abs(joints.get(j, 1e9) - v) < tol
                       for j, (v, tol) in targets.items())
        ok = wait_until(done, timeout, every)
        error = max(abs(joints.get(j, 1e9) - v)
                    for j, (v, _) in targets.items())
        return ok, error

    command('/lift_controller/commands', [0.2])
    ok, error = reach({'lift_joint': (0.2, 0.005)}, 30)
    report.add('lift position', ok, f'0.2 m, error {error * 1000:.1f} mm')
    command('/lift_controller/commands', [0.0])
    reach({'lift_joint': (0.0, 0.005)}, 30)

    command('/head_controller/commands', [0.3, 0.5])
    ok, error = reach({'openarmx_head_pitch_joint': (0.3, 0.01),
                       'openarmx_head_yaw_joint': (0.5, 0.01)}, 20)
    report.add('head position', ok, f'[0.3, 0.5] rad, error {error:.3f} rad')
    command('/head_controller/commands', [0.0, 0.0])
    reach({'openarmx_head_yaw_joint': (0.0, 0.01)}, 20)

    # -------------------------------------------------------------- arms
    arm_targets = {
        'left': [-0.5, -0.5, 0.3, 0.8, 0.3, 0.2, 0.3],
        'right': [0.5, 0.5, -0.3, 0.8, -0.3, -0.2, -0.3],
    }

    for side, target in arm_targets.items():
        names = [f'openarmx_{side}_joint{i}' for i in range(1, 8)]
        hold = max(abs(joints[j]) for j in names)
        report.add(f'{side} arm holds pose', hold < 0.02,
                   f'max deviation {hold:.3f} rad at rest')

        trajectory = JointTrajectory(joint_names=names, points=[
            JointTrajectoryPoint(positions=target,
                                 time_from_start=Duration(sec=2))])
        publish(f'/{side}_arm_controller/joint_trajectory', JointTrajectory,
                trajectory)
        ok, error = reach({j: (v, 0.01) for j, v in zip(names, target)}, 30)
        report.add(f'{side} arm trajectory', ok,
                   f'max error {error:.3f} rad')

        trajectory.points[0].positions = [0.0] * 7
        publish(f'/{side}_arm_controller/joint_trajectory', JointTrajectory,
                trajectory)
        reach({j: (0.0, 0.01) for j in names}, 30)

    # ---------------------------------------------------------- grippers
    fingers = {
        side: [f'openarmx_{side}_finger_joint1',
               f'openarmx_{side}_finger_joint2']
        for side in ('left', 'right')
    }
    worst = 0.0
    ok = True

    for cycle in range(2):
        for value in (0.04, 0.0):
            for side in fingers:
                command(f'/{side}_gripper_controller/commands', [value, value])
            done, error = reach(
                {j: (value, 0.002) for js in fingers.values() for j in js}, 20)
            ok &= done
            worst = max(worst, error)

    report.add('grippers open/close', ok,
               f'2 cycles, 4 fingers, max error {worst * 1000:.1f} mm')

    # -------------------------------------------------------------- base
    print('\nMobile base', flush=True)

    def drive(vx=0.0, vy=0.0, wz=0.0):
        twist = Twist()
        twist.linear.x, twist.linear.y, twist.angular.z = vx, vy, wz
        return lambda: publish('/cmd_vel', Twist, twist)

    def measure(vx, vy, wz, settle=2.0, window=2.0):
        keep_driving = drive(vx, vy, wz)
        spin_sim(settle, keep_driving)
        x0, y0, yaw0, t0 = model_pose()
        spin_sim(window, keep_driving)
        x1, y1, yaw1, t1 = model_pose()
        dt = t1 - t0
        dx, dy = x1 - x0, y1 - y0
        forward = math.cos(yaw0) * dx + math.sin(yaw0) * dy
        lateral = -math.sin(yaw0) * dx + math.cos(yaw0) * dy
        turn = math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0))
        spin_sim(1.5, drive())   # stop
        return forward / dt, lateral / dt, turn / dt, dt

    for label, (vx, vy, wz) in {
        'forward': (0.2, 0.0, 0.0),
        'sideways': (0.0, 0.2, 0.0),
    }.items():
        mvx, mvy, mwz, dt = measure(vx, vy, wz)
        error = math.hypot(mvx - vx, mvy - vy)
        report.add(f'base {label}', error < 0.05 * 0.2 and abs(mwz) < 0.05,
                   f'cmd ({vx}, {vy}) m/s -> ({mvx:+.3f}, {mvy:+.3f}) m/s, '
                   f'{mwz:+.3f} rad/s over {dt:.1f} s')

    # In-place rotation runs ~8 % below the command (tire scrub of the
    # 60 mm wide tires); measured with the IMU gyro when available, which is
    # steadier than ground-truth poses sampled through the ign CLI
    imu_name = next((n for n, c in sensors.items() if c['type'] == 'imu'),
                    None)

    if imu_name:
        mount = quat_matrix(
            transform('base_link', sensors[imu_name]['link']).rotation)
        spin_sim(2.0, drive(wz=0.5))   # accelerate and settle
        buffers[imu_name].clear()
        spin_sim(2.0, drive(wz=0.5))   # steady rotation only
        rates = [(mount @ [m.angular_velocity.x, m.angular_velocity.y,
                           m.angular_velocity.z])[2]
                 for m in buffers[imu_name]]
        spin_sim(1.5, drive())
        mwz = float(np.mean(rates))
        source = 'IMU gyro'
    else:
        # short window: the yaw difference must stay below 180 deg
        _, _, mwz, _ = measure(0.0, 0.0, 0.5, settle=2.0, window=2.0)
        source = 'ground-truth pose'

    report.add('base rotation', abs(mwz - 0.5) < 0.15 * 0.5,
               f'cmd 0.5 rad/s -> {mwz:+.3f} rad/s ({source}; ~8 % tire '
               f'scrub expected)')

    # tipping: reverse at 0.3 m/s, base pitch from the IMU orientation

    if imu_name:
        spin_sim(2.0, drive(0.3))
        buffers[imu_name].clear()   # keep only the reversal and the stop
        spin_sim(2.0, drive(-0.3))
        spin_sim(1.5, drive())
        pitches = []
        for msg in buffers[imu_name]:
            base = quat_matrix(msg.orientation) @ mount.T
            pitches.append(math.degrees(math.asin(-base[2, 0])))
        peak = max(abs(p) for p in pitches) if pitches else float('nan')
        report.add('base no tipping on reversal', peak < 2.0,
                   f'max |pitch| {peak:.2f} deg (forward -> reverse 0.3 m/s)')

    # ---------------------------------------------------------- odometry
    print('\nOdometry', flush=True)

    odom = buffers['odom']
    hz = rate(odom[-200:])
    report.add('odometry topic', hz > 50 and odom[-1].header.frame_id == 'odom'
               and odom[-1].child_frame_id == 'base_link',
               f'/odom {hz:.0f} Hz, {odom[-1].header.frame_id} -> '
               f'{odom[-1].child_frame_id}')
    try:
        transform('odom', 'base_link')
        report.add('odometry TF', True, 'odom -> base_link')
    except Exception as error:  # tf2 lookup exceptions
        report.add('odometry TF', False, str(error))

    truth_name = next((n for n, c in sensors.items()
                       if c['type'] == 'ground_truth_odometry'), None)

    def planar(msg):
        q = msg.pose.pose.orientation
        return (msg.pose.pose.position.x, msg.pose.pose.position.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y),
                           1 - 2 * (q.y * q.y + q.z * q.z)))

    ekf = buffers['ekf']

    def odom_delta(vx, wz, seconds):
        """Displacement seen by /odom, the EKF (if running) and the
        ground truth."""
        sources = {'odom': odom, 'truth': buffers[truth_name]}
        if ekf:
            sources['ekf'] = ekf
        start = {k: planar(v[-1]) for k, v in sources.items()}
        spin_sim(seconds, drive(vx=vx, wz=wz))
        spin_sim(1.5, drive())
        end = {k: planar(v[-1]) for k, v in sources.items()}

        def delta(a, b):
            return (math.hypot(b[0] - a[0], b[1] - a[1]),
                    math.degrees(math.atan2(math.sin(b[2] - a[2]),
                                            math.cos(b[2] - a[2]))))
        return {k: delta(start[k], end[k]) for k in sources}

    if truth_name:
        truth = buffers[truth_name][-1]
        report.add('ground truth topic',
                   truth.header.frame_id == sensors[truth_name]['frame']
                   and truth.child_frame_id == sensors[truth_name]['link'],
                   f'{sensors[truth_name]["topic"]}, '
                   f'{truth.header.frame_id} -> {truth.child_frame_id}')

        forward = odom_delta(0.3, 0.0, 1 / 0.3 + 0.2)
        true_dist = forward['truth'][0]
        report.add('odometry 1 m forward',
                   abs(forward['odom'][0] - true_dist) < 0.02,
                   f'odom {forward["odom"][0]:.3f} m, ground truth '
                   f'{true_dist:.3f} m')

        turn = odom_delta(0.0, 0.5, math.radians(90) / 0.5 + 0.25)
        true_turn = turn['truth'][1]
        report.add('odometry 90 deg turn', None,
                   f'odom {turn["odom"][1]:.1f} deg, ground truth '
                   f'{true_turn:.1f} deg (wheel scrub: odom over-counts '
                   f'turns)')

        if 'ekf' in forward:
            report.add('EKF topic', ekf[-1].header.frame_id == 'odom'
                       and ekf[-1].child_frame_id == 'base_link',
                       f'/odometry/filtered {rate(ekf[-100:]):.0f} Hz, '
                       f'{ekf[-1].header.frame_id} -> '
                       f'{ekf[-1].child_frame_id}')
            report.add('EKF 1 m forward',
                       abs(forward['ekf'][0] - true_dist) < 0.02,
                       f'EKF {forward["ekf"][0]:.3f} m, ground truth '
                       f'{true_dist:.3f} m')
            report.add('EKF 90 deg turn',
                       abs(turn['ekf'][1] - true_turn) < 2.0,
                       f'EKF {turn["ekf"][1]:.1f} deg, ground truth '
                       f'{true_turn:.1f} deg (IMU gyro corrects the scrub)')
        else:
            report.add('EKF', None, 'not running (ekf:=false), skipped')

    # ------------------------------------------- localization, navigation
    if nav_places is not None and truth_name:
        run_nav_checks(report, node, spin, wait_until, transform, planar,
                       buffers[truth_name], nav_places)

    # ------------------------------------------------------- performance
    print('\nPerformance', flush=True)
    rtf = real_time_factor()
    report.add('real time factor', None, f'{rtf:.2f}x (informative)')

    node.destroy_node()
    rclpy.try_shutdown()


# Places of agility_navigation/config/places.yaml visited by --nav, and the
# pose tolerance at arrival: Nav2 goal tolerance (0.10 m, 0.10 rad) plus
# the localization error
NAV_PLACES = ('wall_outlets', 'home')
NAV_TOLERANCE = (0.20, math.radians(8.0))


def run_nav_checks(report, node, spin, wait_until, transform, planar,
                   truth, places):
    """Localization (slam_toolbox) and Nav2 goals against the ground truth.
    Needs a map whose frame equals the Gazebo world (maps/factory)."""

    import rclpy

    from geometry_msgs.msg import PoseStamped
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient

    print('\nLocalization and navigation', flush=True)

    state_client = node.create_client(GetState, '/bt_navigator/get_state')

    def nav2_active():
        if not state_client.wait_for_service(timeout_sec=1.0):
            return False
        future = state_client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        result = future.result()
        return result is not None and result.current_state.label == 'active'

    ok = wait_until(nav2_active, 120)
    report.add('Nav2 active', ok, 'bt_navigator active' if ok
               else 'bt_navigator not active after 120 s')
    if not ok:
        return

    def localization_error():
        tf = transform('map', 'base_link')
        q = tf.rotation
        x, y = tf.translation.x, tf.translation.y
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        tx, ty, tyaw = planar(truth[-1])
        return (math.hypot(x - tx, y - ty),
                abs(math.degrees(math.atan2(math.sin(yaw - tyaw),
                                            math.cos(yaw - tyaw)))))

    try:
        distance, angle = localization_error()
        report.add('localization', distance < 0.10 and angle < 3.0,
                   f'map -> base_link {distance * 100:.1f} cm, '
                   f'{angle:.1f} deg from the ground truth')
    except Exception as error:  # tf2 lookup exceptions
        report.add('localization', False, f'no map -> base_link: {error}')
        return

    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    if not client.wait_for_server(timeout_sec=30.0):
        report.add('Nav2 goals', False, '/navigate_to_pose not available')
        return

    for name in NAV_PLACES:
        x, y, yaw = places[name]
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        accepted = client.send_goal_async(goal)
        wait_until(accepted.done, 30)
        handle = accepted.result() if accepted.done() else None
        if handle is None or not handle.accepted:
            report.add(f'Nav2 goal {name}', False, 'goal rejected')
            continue

        result = handle.get_result_async()
        start = planar(truth[-1])
        travelled = math.hypot(x - start[0], y - start[1])
        # ~0.4 m/s in simulation time; wall time depends on the real-time
        # factor, so allow plenty
        wait_until(result.done, 60 + 40 * travelled)
        if not result.done():
            handle.cancel_goal_async()
            spin(1.0)

        tx, ty, tyaw = planar(truth[-1])
        distance = math.hypot(tx - x, ty - y)
        angle = abs(math.atan2(math.sin(tyaw - yaw), math.cos(tyaw - yaw)))
        succeeded = (result.done() and result.result().status == 4)
        report.add(f'Nav2 goal {name}',
                   succeeded and distance < NAV_TOLERANCE[0]
                   and angle < NAV_TOLERANCE[1],
                   ('reached' if succeeded else 'not reached')
                   + f' ({travelled:.1f} m away), ground truth '
                   f'{distance * 100:.1f} cm, {math.degrees(angle):.1f} deg '
                   f'from the goal')


def lidar_topic(cfg):
    """ROS topic of a lidar: its ros_gz_bridge entry for <topic>/points."""
    bridge = yaml.safe_load(
        (Path(get_package_share_directory('agility_gazebo'))
         / 'config' / 'ros_gz_bridge.yaml').read_text())
    for entry in bridge:
        if entry['gz_topic_name'] == f'{cfg["topic"]}/points':
            return entry['ros_topic_name']
    raise RuntimeError(f'No bridge entry for {cfg["topic"]}/points')


def cloud_floor(point_cloud2, cloud, transform, ground_z):
    """Median height of the lowest points (the floor) in base_link."""
    xyz = np.array([
        [p[0], p[1], p[2]] for p in point_cloud2.read_points(
            cloud, field_names=('x', 'y', 'z'), skip_nans=True)
    ])
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    tf = transform('base_link', cloud.header.frame_id)
    points = (quat_matrix(tf.rotation) @ xyz.T).T + [
        tf.translation.x, tf.translation.y, tf.translation.z]
    # ignore hits on the robot itself, keep points near the expected floor
    far = points[np.linalg.norm(xyz, axis=1) > 1.5]
    near_floor = far[np.abs(far[:, 2] - ground_z) < 0.15]
    return float(np.median(near_floor[:, 2])) if len(near_floor) else \
        float('nan')


# --------------------------------------------------------------------------

def main():

    parser = argparse.ArgumentParser(
        description='Validate the Agility simulation end to end')
    parser.add_argument('--world', default='factory',
                        help='world to launch (default: factory)')
    parser.add_argument('--no-launch', action='store_true',
                        help='check a simulation that is already running '
                             '(robot at rest, simulation playing)')
    parser.add_argument('--timeout', type=float, default=180.0,
                        help='seconds to wait for the controllers')
    parser.add_argument('--nav', action='store_true',
                        help='also start the localization and Nav2 and '
                             'check them (factory world, saved map)')
    parser.add_argument('--no-cameras', action='store_true',
                        help='leave the RGB-D cameras out (cameras:=false): '
                             'faster, and runs without a GPU')
    args = parser.parse_args()

    if args.nav and args.world != 'factory':
        parser.error('--nav needs the factory world (saved map)')

    controllers_cfg = yaml.safe_load(
        (Path(get_package_share_directory('agility_control'))
         / 'config' / 'controllers.yaml').read_text())
    sensors_cfg = yaml.safe_load(
        (Path(get_package_share_directory('agility_gazebo'))
         / 'config' / 'sensors.yaml').read_text()) or {}

    if args.no_cameras:
        sensors_cfg = {name: cfg for name, cfg in sensors_cfg.items()
                       if name == 'frames' or cfg.get('type') != 'rgbd_camera'}

    nav_places = None
    if args.nav:
        nav_places = yaml.safe_load(
            (Path(get_package_share_directory('agility_navigation'))
             / 'config' / 'places.yaml').read_text())[args.world]

    process = None
    log_path = None

    if not args.no_launch:
        # Isolated ROS domain and Gazebo partition for this run; the
        # checks below inherit them
        os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
        os.environ['IGN_PARTITION'] = f'agility_validate_{uuid.uuid4().hex[:8]}'
        log_path = Path(tempfile.gettempdir()) / \
            f'agility_validate_{os.getpid()}.log'
        print(f'Starting headless simulation (world {args.world}, domain '
              f'{os.environ["ROS_DOMAIN_ID"]}), log: {log_path}', flush=True)
        process = start_simulation(args.world, log_path, args.nav,
                                   not args.no_cameras)

    report = Report()

    try:
        run_checks(report, controllers_cfg, sensors_cfg, args.timeout,
                   nav_places)
    except Exception as error:  # report what broke instead of a traceback
        report.add('validation run', False, f'{type(error).__name__}: {error}')
    finally:
        if process is not None:
            print('\nStopping the simulation...', flush=True)
            stop_simulation(process)

    report.print_summary()

    if report.failed() and log_path:
        print(f'Simulation log: {log_path}')

    sys.exit(1 if report.failed() else 0)


if __name__ == '__main__':
    main()
