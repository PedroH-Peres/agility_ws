#!/usr/bin/env python3
"""
Add a simulated ros2_control interface and the gz_ros2_control
plugin to a URDF already prepared by agility_gazebo/prepare_urdf.py.

Commanded joints and their command interface are read from the
controllers YAML, so adding a controller there is enough to expose
its joints. Every other movable joint gets state interfaces only, so
joint_state_broadcaster publishes the full robot state. URDF mimic
joints must be commanded together with their parent (see
check_mimic_joint).
"""

import argparse
import xml.etree.ElementTree as ET

from pathlib import Path

import yaml


HARDWARE_PLUGIN = 'gz_ros2_control/GazeboSimSystem'
SYSTEM_PLUGIN_FILE = 'libgz_ros2_control-system.so'
SYSTEM_PLUGIN_NAME = 'gz_ros2_control::GazeboSimROS2ControlPlugin'


def commanded_joints(controllers_file):
    """
    Map joint name -> command interface from the controller
    parameters (forward_command_controller and
    joint_trajectory_controller layouts).
    """

    config = yaml.safe_load(Path(controllers_file).read_text())

    commands = {}

    for name, section in config.items():

        if name == 'controller_manager':
            continue

        params = (section or {}).get('ros__parameters', {})
        joints = params.get('joints', [])

        if 'interface_name' in params:
            interfaces = [params['interface_name']]
        else:
            interfaces = params.get('command_interfaces', [])

        if len(interfaces) != 1:
            raise ValueError(
                f'{name}: expected one command interface, '
                f'got {interfaces}'
            )

        for joint in joints:

            if joint in commands:
                raise ValueError(
                    f'Joint {joint} is claimed by more than '
                    'one controller'
                )

            commands[joint] = interfaces[0]

    return commands


def check_mimic_joint(name, mimic, commands):
    """
    gz_ros2_control's own mimic coupling (<param name="mimic">) is not
    used: it silently drops the mimic joint's velocity command in some
    runs, leaving that finger still. Mimic joints are instead commanded
    directly by the same controller as the joint they mimic.
    """

    parent = mimic.get('joint')

    if parent in commands and name not in commands:
        raise RuntimeError(
            f'{parent} is commanded but its mimic joint {name} is not: '
            'add it to the same controller or it will not move in Gazebo'
        )


def add_ros2_control(root, commands):

    if root.find('ros2_control') is not None:
        raise RuntimeError(
            'Input URDF still has ros2_control blocks; '
            'run prepare_urdf.py first'
        )

    movable = [
        joint
        for joint in root.findall('joint')
        if joint.get('type') not in ('fixed', 'floating', 'planar')
    ]

    names = {joint.get('name') for joint in movable}

    unknown = set(commands) - names

    if unknown:
        raise RuntimeError(
            f'Controllers reference unknown joints: {sorted(unknown)}'
        )

    control = ET.SubElement(
        root, 'ros2_control',
        {'name': 'AgilitySimSystem', 'type': 'system'}
    )

    hardware = ET.SubElement(control, 'hardware')
    ET.SubElement(hardware, 'plugin').text = HARDWARE_PLUGIN

    state_only = 0

    for joint in movable:

        name = joint.get('name')

        mimic = joint.find('mimic')

        if mimic is not None:
            check_mimic_joint(name, mimic, commands)

        element = ET.SubElement(control, 'joint', {'name': name})

        if name in commands:

            ET.SubElement(
                element, 'command_interface',
                {'name': commands[name]}
            )

            # Start commanded joints at zero
            position = ET.SubElement(
                element, 'state_interface', {'name': 'position'}
            )
            ET.SubElement(
                position, 'param', {'name': 'initial_value'}
            ).text = '0.0'

        else:
            ET.SubElement(
                element, 'state_interface', {'name': 'position'}
            )
            state_only += 1

        ET.SubElement(element, 'state_interface', {'name': 'velocity'})

    print(
        f'[CONTROL] Commanded joints: {len(commands)}; '
        f'state-only joints: {state_only}'
    )

    for name, interface in sorted(commands.items()):
        print(f'[CONTROL]   {name}: {interface}')


def add_gazebo_plugin(root, controllers_file):

    gazebo = ET.SubElement(root, 'gazebo')

    plugin = ET.SubElement(gazebo, 'plugin', {
        'filename': SYSTEM_PLUGIN_FILE,
        'name': SYSTEM_PLUGIN_NAME
    })

    ET.SubElement(plugin, 'robot_param').text = 'robot_description'
    ET.SubElement(
        plugin, 'robot_param_node'
    ).text = 'robot_state_publisher'
    ET.SubElement(plugin, 'parameters').text = str(
        Path(controllers_file).resolve()
    )


def main():

    parser = argparse.ArgumentParser(
        description='Add simulated ros2_control to a prepared URDF'
    )

    parser.add_argument('--input', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--controllers', required=True)

    args = parser.parse_args()

    tree = ET.parse(args.input)
    root = tree.getroot()

    add_ros2_control(root, commanded_joints(args.controllers))
    add_gazebo_plugin(root, args.controllers)

    ET.indent(tree, space='  ')

    tree.write(args.output, encoding='utf-8', xml_declaration=True)

    print(f'[SUCCESS] Control model saved to: {args.output}')


if __name__ == '__main__':
    main()
