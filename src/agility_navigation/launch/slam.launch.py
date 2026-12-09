"""
2D mapping or localization with slam_toolbox.

    mode:=mapping       build a new map (save it with save_map.py)
    mode:=localization  localize in a saved map (map:=<path without extension>)

Needs a running robot (simulation.launch.py, or the real robot) providing
/mid360/points and the TF odom -> base_link. Included by
simulation.launch.py with slam:=mapping|localization.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def launch_setup(context):

    share = Path(get_package_share_directory('agility_navigation'))
    config = share / 'config'

    mode = context.launch_configurations['mode']
    map_path = context.launch_configurations['map']

    # 3D lidar point cloud -> 2D /scan
    scan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        output='screen',
        parameters=[str(config / 'pointcloud_to_laserscan.yaml')],
        remappings=[('cloud_in', '/mid360/points'), ('scan', '/scan')]
    )

    if mode == 'mapping':
        slam = Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[str(config / 'slam_mapping.yaml')]
        )
        return [scan, slam]

    # Localization: the pose graph saved by save_map.py
    if not map_path:
        map_path = str(share / 'maps' / context.launch_configurations['world'])

    if not Path(map_path + '.posegraph').is_file():
        raise RuntimeError(
            f'No saved map at {map_path}.posegraph. Build one with '
            'slam:=mapping and save it with "ros2 run agility_navigation '
            'save_map.py" (then colcon build), or pass map:=<path without '
            'extension>.')

    # Initial pose of the robot in the map. The map frame is the pose where
    # mapping started; maps shipped in maps/ were built from the default
    # spawn pose (x=0, y=0, yaw=0), so map = Gazebo world there.
    start_pose = [float(context.launch_configurations[key])
                  for key in ('x', 'y', 'yaw')]

    slam = Node(
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            str(config / 'slam_localization.yaml'),
            {'map_file_name': map_path, 'map_start_pose': start_pose}
        ]
    )
    return [scan, slam]


def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            'mode',
            default_value='mapping',
            choices=['mapping', 'localization'],
            description='mapping: build a new map; localization: localize '
                        'in a saved map'
        ),

        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Saved map for localization: path without '
                        'extension (<map>.posegraph/.data). Default: '
                        'maps/<world> of this package'
        ),

        DeclareLaunchArgument(
            'world',
            default_value='factory',
            description='Name of the default map for localization'
        ),

        DeclareLaunchArgument('x', default_value='0.0',
                              description='Initial x in the map (m)'),
        DeclareLaunchArgument('y', default_value='0.0',
                              description='Initial y in the map (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0',
                              description='Initial yaw in the map (rad)'),

        OpaqueFunction(function=launch_setup)
    ])
