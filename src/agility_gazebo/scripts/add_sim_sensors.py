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
}


def noise(parent, stddev):
    element = ET.SubElement(parent, 'noise', {'type': 'gaussian'})
    ET.SubElement(element, 'mean').text = '0.0'
    ET.SubElement(element, 'stddev').text = str(stddev)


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

    for group, key in (('angular_velocity', 'angular_velocity_stddev'),
                       ('linear_acceleration', 'linear_acceleration_stddev')):
        element = ET.SubElement(imu, group)
        for axis in ('x', 'y', 'z'):
            noise(ET.SubElement(element, axis), config[key])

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


BUILDERS = {
    'imu': imu_sensor,
    'gpu_lidar': lidar_sensor,
}


def main():

    parser = argparse.ArgumentParser(
        description='Add simulated sensors to a prepared URDF'
    )
    parser.add_argument('--input', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--sensors', required=True)
    args = parser.parse_args()

    tree = ET.parse(args.input)
    root = tree.getroot()
    links = {link.get('name') for link in root.findall('link')}

    config = yaml.safe_load(Path(args.sensors).read_text()) or {}
    types = set()

    for name, sensor in config.items():

        if not sensor.get('enabled', True):
            print(f'[SENSOR] {name}: disabled')
            continue

        kind = sensor['type']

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
