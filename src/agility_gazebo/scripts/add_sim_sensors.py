#!/usr/bin/env python3
"""
Attach simulated Gazebo sensors to a prepared URDF, as configured in
config/sensors.yaml.

Each sensor goes in a <gazebo reference="link"> block. The links are fixed
to base_link, so the URDF to SDF conversion merges them into base_link and
moves the sensor with the right pose; ignition_frame_id keeps the original
link name in the messages so they match the TF tree.
"""

import argparse
import math
import xml.etree.ElementTree as ET

from pathlib import Path

import yaml


# Gazebo systems that make each sensor type produce data. Attached to the
# robot model, so any world works without listing them.
SYSTEMS = {
    'imu': ('ignition-gazebo-imu-system', 'ignition::gazebo::systems::Imu',
            {}),
    # Rendering-based sensors (lidar, cameras) share one Sensors system
    'gpu_lidar': ('ignition-gazebo-sensors-system',
                  'ignition::gazebo::systems::Sensors',
                  {'render_engine': 'ogre2'}),
    'rgbd_camera': ('ignition-gazebo-sensors-system',
                    'ignition::gazebo::systems::Sensors',
                    {'render_engine': 'ogre2'}),
}


def noise(parent, stddev, bias=None):
    """
    Gaussian noise. bias (optional) adds the bias terms of a MEMS sensor:
      bias_stddev: constant offset per axis, drawn once at startup
        (Gazebo picks |N(0, bias_stddev)| with a random sign)
      dynamic_bias_stddev, dynamic_bias_correlation_time: slow random
        variation of the bias (first-order Gauss-Markov process)
    """
    element = ET.SubElement(parent, 'noise', {'type': 'gaussian'})
    ET.SubElement(element, 'mean').text = '0.0'
    ET.SubElement(element, 'stddev').text = str(stddev)

    for key, value in (bias or {}).items():
        ET.SubElement(element, key).text = str(value)
    if bias and 'bias_stddev' in bias:
        ET.SubElement(element, 'bias_mean').text = '0.0'


def imu_sensor(name, config):

    sensor = ET.Element('sensor', {'name': name, 'type': 'imu'})

    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = str(config['update_rate'])
    ET.SubElement(sensor, 'topic').text = config['topic']
    ET.SubElement(sensor, 'ignition_frame_id').text = config['link']

    imu = ET.SubElement(sensor, 'imu')

    # Orientation relative to a fixed world frame (ENU, as REP-145 expects)
    # instead of the sensor's own starting pose
    reference = ET.SubElement(imu, 'orientation_reference_frame')
    ET.SubElement(reference, 'localization').text = 'ENU'

    bias_keys = ('bias_stddev', 'dynamic_bias_stddev',
                 'dynamic_bias_correlation_time')

    for group in ('angular_velocity', 'linear_acceleration'):
        bias = {key: config[f'{group}_{key}'] for key in bias_keys
                if config.get(f'{group}_{key}')}
        element = ET.SubElement(imu, group)
        for axis in ('x', 'y', 'z'):
            noise(ET.SubElement(element, axis), config[f'{group}_stddev'],
                  bias)

    return sensor


def lidar_sensor(name, config):

    sensor = ET.Element('sensor', {'name': name, 'type': 'gpu_lidar'})

    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = str(config['update_rate'])
    ET.SubElement(sensor, 'topic').text = config['topic']
    ET.SubElement(sensor, 'ignition_frame_id').text = config['link']
    ET.SubElement(sensor, 'visualize').text = 'false'

    lidar = ET.SubElement(sensor, 'lidar')
    scan = ET.SubElement(lidar, 'scan')

    horizontal = ET.SubElement(scan, 'horizontal')
    ET.SubElement(horizontal, 'samples').text = str(
        config['horizontal_samples'])
    ET.SubElement(horizontal, 'resolution').text = '1'
    ET.SubElement(horizontal, 'min_angle').text = str(-math.pi)
    ET.SubElement(horizontal, 'max_angle').text = str(math.pi)

    vertical = ET.SubElement(scan, 'vertical')
    ET.SubElement(vertical, 'samples').text = str(config['vertical_samples'])
    ET.SubElement(vertical, 'resolution').text = '1'
    ET.SubElement(vertical, 'min_angle').text = str(
        math.radians(config['vertical_min_deg']))
    ET.SubElement(vertical, 'max_angle').text = str(
        math.radians(config['vertical_max_deg']))

    range_ = ET.SubElement(lidar, 'range')
    ET.SubElement(range_, 'min').text = str(config['range_min'])
    ET.SubElement(range_, 'max').text = str(config['range_max'])
    ET.SubElement(range_, 'resolution').text = '0.01'

    # Lidar noise takes <type> as an element (IMU noise uses an attribute)
    lidar_noise = ET.SubElement(lidar, 'noise')
    ET.SubElement(lidar_noise, 'type').text = 'gaussian'
    ET.SubElement(lidar_noise, 'mean').text = '0.0'
    ET.SubElement(lidar_noise, 'stddev').text = str(config['range_stddev'])

    return sensor


def rgbd_camera_sensor(name, config):

    sensor = ET.Element('sensor', {'name': name, 'type': 'rgbd_camera'})

    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = str(config['update_rate'])
    ET.SubElement(sensor, 'topic').text = config['topic']
    # Images, depth, camera info and points in the optical frame (ROS)
    ET.SubElement(sensor, 'ignition_frame_id').text = config['optical_frame']
    ET.SubElement(sensor, 'visualize').text = 'false'

    camera = ET.SubElement(sensor, 'camera')
    ET.SubElement(camera, 'horizontal_fov').text = str(
        math.radians(config['horizontal_fov_deg']))

    image = ET.SubElement(camera, 'image')
    ET.SubElement(image, 'width').text = str(config['width'])
    ET.SubElement(image, 'height').text = str(config['height'])
    ET.SubElement(image, 'format').text = 'R8G8B8'

    clip = ET.SubElement(camera, 'clip')
    ET.SubElement(clip, 'near').text = str(config['near'])
    ET.SubElement(clip, 'far').text = str(config['far'])

    depth_clip = ET.SubElement(
        ET.SubElement(camera, 'depth_camera'), 'clip'
    )
    ET.SubElement(depth_clip, 'near').text = str(config['near'])
    ET.SubElement(depth_clip, 'far').text = str(config['far'])

    return sensor


def add_frames(root, frames):
    """Fixed frames for sensors that have none in the vendor URDF."""

    links = {link.get('name') for link in root.findall('link')}

    for frame in frames:

        if frame['parent'] not in links:
            raise ValueError(
                f'Frame {frame["name"]}: parent {frame["parent"]} not in URDF'
            )

        if frame['name'] in links:
            raise ValueError(f'Frame {frame["name"]} already in URDF')

        ET.SubElement(root, 'link', {'name': frame['name']})

        joint = ET.SubElement(root, 'joint', {
            'name': f'{frame["name"]}_joint', 'type': 'fixed'
        })
        ET.SubElement(joint, 'parent', {'link': frame['parent']})
        ET.SubElement(joint, 'child', {'link': frame['name']})
        ET.SubElement(joint, 'origin', {
            'xyz': ' '.join(str(v) for v in frame['xyz']),
            'rpy': ' '.join(str(v) for v in frame['rpy'])
        })

        links.add(frame['name'])
        print(f'[FRAME] {frame["name"]} on {frame["parent"]}')


def ground_truth_odometry(root, name, config):
    """Gazebo OdometryPublisher system on the robot model (not a sensor:
    no link block). Its TF goes to an unbridged Gazebo topic, so it does not
    compete with the wheel odometry TF."""

    gazebo = ET.SubElement(root, 'gazebo')
    plugin = ET.SubElement(gazebo, 'plugin', {
        'filename': 'ignition-gazebo-odometry-publisher-system',
        'name': 'ignition::gazebo::systems::OdometryPublisher'
    })

    for key, value in (('odom_frame', config['frame']),
                       ('robot_base_frame', config['link']),
                       ('odom_topic', config['topic']),
                       ('odom_publish_frequency', config['update_rate']),
                       ('tf_topic', f'{config["topic"]}/tf'),
                       ('dimensions', 3)):
        ET.SubElement(plugin, key).text = str(value)


# Model-level systems configured like sensors (no <gazebo reference> block)
MODEL_SYSTEMS = {
    'ground_truth_odometry': ground_truth_odometry,
}


BUILDERS = {
    'imu': imu_sensor,
    'gpu_lidar': lidar_sensor,
    'rgbd_camera': rgbd_camera_sensor,
}


def main():

    parser = argparse.ArgumentParser(
        description='Add simulated sensors to a prepared URDF'
    )
    parser.add_argument('--input', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--sensors', required=True)
    parser.add_argument('--disable-type', action='append', default=[],
                        metavar='TYPE',
                        help='Leave out the sensors of this type (e.g. '
                             'rgbd_camera); can be repeated')
    args = parser.parse_args()

    tree = ET.parse(args.input)
    root = tree.getroot()

    config = yaml.safe_load(Path(args.sensors).read_text()) or {}

    add_frames(root, config.pop('frames', []))

    links = {link.get('name') for link in root.findall('link')}
    types = set()

    for name, sensor in config.items():

        if not sensor.get('enabled', True):
            print(f'[SENSOR] {name}: disabled')
            continue

        if sensor['type'] in args.disable_type:
            print(f'[SENSOR] {name}: {sensor["type"]} disabled by argument')
            continue

        kind = sensor['type']

        if kind in MODEL_SYSTEMS:
            MODEL_SYSTEMS[kind](root, name, sensor)
            print(f'[SENSOR] {name}: {kind} -> {sensor["topic"]} at '
                  f'{sensor["update_rate"]} Hz')
            continue

        if kind not in BUILDERS:
            raise ValueError(f'{name}: unsupported sensor type {kind}')

        if sensor['link'] not in links:
            raise ValueError(f'{name}: link {sensor["link"]} not in URDF')

        gazebo = ET.SubElement(root, 'gazebo', {'reference': sensor['link']})
        gazebo.append(BUILDERS[kind](name, sensor))
        types.add(kind)

        print(f'[SENSOR] {name}: {kind} on {sensor["link"]} -> '
              f'{sensor["topic"]} at {sensor["update_rate"]} Hz')

    systems = {SYSTEMS[kind][:2]: SYSTEMS[kind][2] for kind in sorted(types)}

    for (filename, plugin), options in systems.items():
        gazebo = ET.SubElement(root, 'gazebo')
        element = ET.SubElement(
            gazebo, 'plugin', {'filename': filename, 'name': plugin}
        )
        for key, value in options.items():
            ET.SubElement(element, key).text = value

    ET.indent(tree, space='  ')
    tree.write(args.output, encoding='utf-8', xml_declaration=True)

    print(f'[SUCCESS] Sensor model saved to: {args.output}')


if __name__ == '__main__':
    main()
