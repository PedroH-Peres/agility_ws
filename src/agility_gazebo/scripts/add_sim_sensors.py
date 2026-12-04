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
import xml.etree.ElementTree as ET

from pathlib import Path

import yaml


# Gazebo systems that make each sensor type produce data. Attached to the
# robot model, so any world works without listing them.
SYSTEMS = {
    'imu': ('ignition-gazebo-imu-system', 'ignition::gazebo::systems::Imu'),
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


BUILDERS = {
    'imu': imu_sensor,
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

    for kind in sorted(types):
        filename, plugin = SYSTEMS[kind]
        gazebo = ET.SubElement(root, 'gazebo')
        ET.SubElement(gazebo, 'plugin', {'filename': filename, 'name': plugin})

    ET.indent(tree, space='  ')
    tree.write(args.output, encoding='utf-8', xml_declaration=True)

    print(f'[SUCCESS] Sensor model saved to: {args.output}')


if __name__ == '__main__':
    main()
