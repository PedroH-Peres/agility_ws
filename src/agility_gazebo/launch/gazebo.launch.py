import os
import signal
import subprocess

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.actions import SetEnvironmentVariable
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def is_true(context, name):
    value = LaunchConfiguration(name).perform(context)
    return value.lower() in ('true', '1', 'yes')


def kill_gazebo(context):
    """
    With gz_ros2_control loaded, rclcpp takes over SIGINT/SIGTERM
    inside Gazebo, so Ctrl+C only stops the controller_manager and
    the 'ign gazebo server' child can be left orphaned. Force-stop
    the Gazebo processes of this launch's process group (orphans
    keep it; Gazebo started from other terminals does not share it).
    """

    result = subprocess.run(
        ['pgrep', '-g', str(os.getpgrp()), '-f', '^ign gazebo'],
        capture_output=True, text=True
    )

    for pid in result.stdout.split():
        try:
            os.kill(int(pid), signal.SIGKILL)
        except ProcessLookupError:
            pass

    return []


def launch_setup(context):

    package_dir = get_package_share_directory(
        'agility_gazebo'
    )

    ros_gz_dir = get_package_share_directory(
        'ros_gz_sim'
    )

    world_file = os.path.join(
        package_dir,
        'worlds',
        'empty.sdf'
    )

    # Robot description packages
    description_packages = [
        'openarmx_description',
        'openarmx_head_description',
        'openarmx_integrated_description',
        'lift_slide_description',
        'swerve_description'
    ]

    resource_paths = []

    for package in description_packages:
        share_dir = get_package_share_directory(package)
        resource_paths.append(os.path.dirname(share_dir))

    existing_path = os.environ.get(
        'IGN_GAZEBO_RESOURCE_PATH', ''
    )

    if existing_path:
        resource_paths.append(existing_path)

    gazebo_resources = SetEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH',
        value=os.pathsep.join(resource_paths)
    )

    # -s: server only (no GUI); -r: start running instead of paused
    flags = ['-v 4']

    if is_true(context, 'headless'):
        flags.append('-s')

    if is_true(context, 'run'):
        flags.append('-r')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ros_gz_dir,
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': f'{" ".join(flags)} "{world_file}"',
            # Closing the Gazebo window ends the whole launch
            'on_exit_shutdown': 'true'
        }.items()
    )

    stop_gazebo = RegisterEventHandler(
        OnShutdown(
            on_shutdown=[OpaqueFunction(function=kill_gazebo)]
        )
    )

    return [
        gazebo_resources,
        stop_gazebo,
        gazebo
    ]


def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run the Gazebo server without the GUI'
        ),

        DeclareLaunchArgument(
            'run',
            default_value='false',
            description='Start the simulation running instead of paused'
        ),

        OpaqueFunction(function=launch_setup)
    ])
