import os
import signal
import uuid

from pathlib import Path

from ament_index_python.packages import get_package_share_directory

import launch.logging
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


# Every Gazebo process started by this launch inherits this variable,
# including a server that ends up orphaned or in its own process group
SESSION_VARIABLE = 'AGILITY_GAZEBO_SESSION'
SESSION_ID = uuid.uuid4().hex


def gazebo_processes():
    """PIDs of the Gazebo processes started by this launch."""

    marker = f'{SESSION_VARIABLE}={SESSION_ID}'.encode()
    pids = []

    for entry in Path('/proc').iterdir():

        if not entry.name.isdigit():
            continue

        try:
            cmdline = (entry / 'cmdline').read_bytes()
            environ = (entry / 'environ').read_bytes()
        except OSError:
            continue

        if b'gazebo' in cmdline and marker in environ.split(b'\0'):
            pids.append(int(entry.name))

    return pids


def kill_gazebo(context):
    """
    With gz_ros2_control loaded, rclcpp takes over SIGINT/SIGTERM
    inside Gazebo, so Ctrl+C only stops the controller_manager and
    the 'ign gazebo server' child is left orphaned. Force-stop every
    Gazebo process of this launch session.
    """

    logger = launch.logging.get_logger('agility_gazebo')
    pids = gazebo_processes()

    for pid in pids:
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass

    logger.info(f'Stopped Gazebo processes: {pids or "none left"}')

    return []


def forward_hangup_to_interrupt():
    """
    Closing the terminal sends SIGHUP, which kills ros2 launch at once
    without running its shutdown (and kill_gazebo), leaving nodes and
    the Gazebo server orphaned. Treat it like Ctrl+C instead.
    """

    def on_hangup(signum, frame):
        os.kill(os.getpid(), signal.SIGINT)

    try:
        signal.signal(signal.SIGHUP, on_hangup)
    except ValueError:
        # Only possible from the main thread; keep default otherwise
        pass


def launch_setup(context):

    forward_hangup_to_interrupt()


    package_dir = get_package_share_directory(
        'agility_gazebo'
    )

    ros_gz_dir = get_package_share_directory(
        'ros_gz_sim'
    )

    world = LaunchConfiguration('world').perform(context)

    world_file = os.path.join(
        package_dir,
        'worlds',
        f'{world}.sdf'
    )

    if not os.path.isfile(world_file):
        raise RuntimeError(f'World not found: {world_file}')

    # Robot description packages
    description_packages = [
        'openarmx_description',
        'openarmx_head_description',
        'openarmx_integrated_description',
        'lift_slide_description',
        'swerve_description'
    ]

    # Environment models (model://...) of this package
    resource_paths = [os.path.join(package_dir, 'models')]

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
        # Rendering sensors (lidar, cameras) need a GPU context without a
        # window: use EGL headless rendering
        flags += ['-s', '--headless-rendering']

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

    session_marker = SetEnvironmentVariable(
        name=SESSION_VARIABLE,
        value=SESSION_ID
    )

    return [
        gazebo_resources,
        session_marker,
        stop_gazebo,
        gazebo
    ]


def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            'world',
            default_value='factory',
            description='World file in agility_gazebo/worlds, without '
                        '.sdf: factory (electrical maintenance hall) or empty'
        ),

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
