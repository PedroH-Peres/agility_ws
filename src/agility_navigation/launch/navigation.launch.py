"""
Nav2 navigation servers (config/nav2.yaml), started by a lifecycle manager.

Needs map -> odom from a localization (slam.launch.py) and the odometry
odom -> base_link. Included by simulation.launch.py with nav:=true.

Send goals with the "2D Goal Pose" tool of RViz (topic /goal_pose), the
NavigateToPose action, or go_to.py (named places of config/places.yaml).
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    params = str(Path(get_package_share_directory('agility_navigation'))
                 / 'config' / 'nav2.yaml')

    def server(package, executable, name=None, remappings=()):
        return Node(
            package=package,
            executable=executable,
            name=name or executable,
            output='screen',
            parameters=[params],
            remappings=list(remappings)
        )

    return LaunchDescription([
        # Controller output goes through the velocity smoother
        server('nav2_controller', 'controller_server',
               remappings=[('cmd_vel', 'cmd_vel_nav')]),
        server('nav2_planner', 'planner_server'),
        server('nav2_behaviors', 'behavior_server'),
        server('nav2_bt_navigator', 'bt_navigator'),
        server('nav2_waypoint_follower', 'waypoint_follower'),
        server('nav2_velocity_smoother', 'velocity_smoother',
               remappings=[('cmd_vel', 'cmd_vel_nav'),
                           ('cmd_vel_smoothed', 'cmd_vel')]),
        server('nav2_lifecycle_manager', 'lifecycle_manager',
               name='lifecycle_manager_navigation'),
    ])
