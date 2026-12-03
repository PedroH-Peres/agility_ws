import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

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

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ros_gz_dir,
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': f'-v 4 "{world_file}"'
        }.items()
    )

    return LaunchDescription([
        gazebo_resources,
        gazebo
    ])
