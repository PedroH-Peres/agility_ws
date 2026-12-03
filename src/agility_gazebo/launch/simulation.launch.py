import os
import sys
import tempfile
import subprocess
import xml.etree.ElementTree as ET

from pathlib import Path

import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction
)
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)
from launch_ros.actions import Node


def launch_setup(context):

    gazebo_dir = Path(
        get_package_share_directory('agility_gazebo')
    )

    description_dir = Path(
        get_package_share_directory(
            'openarmx_integrated_description'
        )
    )

    # Robot configuration
    robot_name = LaunchConfiguration(
        'robot_name'
    ).perform(context)

    x = LaunchConfiguration('x').perform(context)
    y = LaunchConfiguration('y').perform(context)
    z = LaunchConfiguration('z').perform(context)

    # Temporary simulation files
    output_dir = Path(
        tempfile.mkdtemp(prefix='agility_sim_')
    )

    original_urdf = output_dir / 'agility.urdf'
    simulation_urdf = output_dir / 'agility_sim.urdf'
    simulation_sdf = output_dir / 'agility_sim.sdf'

    # Generate original URDF from Xacro
    xacro_file = (
        description_dir
        / 'urdf'
        / 'openarmx_integrated_robot.urdf.xacro'
    )

    robot_description = xacro.process_file(
        str(xacro_file)
    ).toxml()

    original_urdf.write_text(
        robot_description,
        encoding='utf-8'
    )

    # Apply simulation corrections
    prepare_script = (
        gazebo_dir / 'scripts' / 'prepare_urdf.py'
    )

    subprocess.run([
        sys.executable,
        str(prepare_script),
        '--input',
        str(original_urdf),
        '--output',
        str(simulation_urdf)
    ], check=True)

    # Convert URDF to SDF
    with simulation_sdf.open('w') as sdf_file:

        subprocess.run([
            'ign',
            'sdf',
            '-p',
            str(simulation_urdf)
        ], stdout=sdf_file, check=True)

    # Validate SDF
    subprocess.run([
        'ign',
        'sdf',
        '-k',
        str(simulation_sdf)
    ], check=True)

    # Ensure that no movable joints were lost
    urdf_root = ET.parse(simulation_urdf).getroot()
    sdf_root = ET.parse(simulation_sdf).getroot()

    urdf_joints = {
        joint.get('name')
        for joint in urdf_root.findall('joint')
        if joint.get('type') != 'fixed'
    }

    sdf_joints = {
        joint.get('name')
        for joint in sdf_root.iter('joint')
        if joint.get('type') != 'fixed'
    }

    missing_joints = urdf_joints - sdf_joints

    if missing_joints:
        raise RuntimeError(
            f'Missing joints: {missing_joints}'
        )

    # Start Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(
                gazebo_dir
                / 'launch'
                / 'gazebo.launch.py'
            )
        )
    )

    # Spawn robot
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_agility',
        output='screen',
        arguments=[
            '-world', 'agility_world',
            '-name', robot_name,
            '-file', str(simulation_sdf),
            '-x', x,
            '-y', y,
            '-z', z
        ]
    )

    return [
        gazebo,
        spawn_robot
    ]


def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            'robot_name',
            default_value='agility_01'
        ),

        DeclareLaunchArgument(
            'x',
            default_value='0.0'
        ),

        DeclareLaunchArgument(
            'y',
            default_value='0.0'
        ),

        DeclareLaunchArgument(
            'z',
            default_value='0.2'
        ),

        OpaqueFunction(function=launch_setup)
    ])
