#!/usr/bin/env python3
"""
Send the robot to named places (config/places.yaml) with Nav2.

    ros2 run agility_navigation go_to.py --list
    ros2 run agility_navigation go_to.py electrical_cabinets
    ros2 run agility_navigation go_to.py wall_outlets transformer home
    ros2 run agility_navigation go_to.py --pose 2.0 -1.0 0.0

Several places are visited in order. Needs the simulation (or robot)
running with nav:=true.
"""

import argparse
import math
import sys

from pathlib import Path

import rclpy
import yaml

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def load_places(world):
    path = (Path(get_package_share_directory('agility_navigation'))
            / 'config' / 'places.yaml')
    places = yaml.safe_load(path.read_text()) or {}
    if world not in places:
        sys.exit(f'No places for world "{world}" in {path}')
    return places[world]


def make_pose(navigator, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main():
    # Progress also when the output is piped or logged
    sys.stdout.reconfigure(line_buffering=True)

    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('places', nargs='*', help='Place names, in order')
    parser.add_argument('--pose', nargs=3, type=float,
                        metavar=('X', 'Y', 'YAW'),
                        help='Go to a pose in the map frame instead')
    parser.add_argument('--world', default='factory',
                        help='Section of places.yaml (default: factory)')
    parser.add_argument('--list', action='store_true',
                        help='List the places and exit')
    args = parser.parse_args()

    places = load_places(args.world)

    if args.list or not (args.places or args.pose):
        for name, (x, y, yaw) in places.items():
            print(f'  {name:22s} x {x:6.2f}  y {y:6.2f}  '
                  f'yaw {math.degrees(yaw):6.1f} deg')
        return

    targets = []
    if args.pose:
        targets.append(('pose', args.pose))
    for name in args.places:
        if name not in places:
            sys.exit(f'Unknown place "{name}". Places: '
                     + ', '.join(places))
        targets.append((name, places[name]))

    rclpy.init()
    navigator = BasicNavigator()
    failed = False

    try:
        # The localization is slam_toolbox (not a lifecycle node like AMCL):
        # only wait for the Nav2 navigator to be active
        navigator.waitUntilNav2Active(localizer='bt_navigator')

        for name, (x, y, yaw) in targets:
            print(f'Going to {name} ({x:.2f}, {y:.2f}, '
                  f'{math.degrees(yaw):.0f} deg)')
            navigator.goToPose(make_pose(navigator, x, y, yaw))

            last = None
            elapsed = 0.0
            while not navigator.isTaskComplete():
                feedback = navigator.getFeedback()
                if feedback:
                    # Simulation (or robot) time since the goal was accepted
                    elapsed = (feedback.navigation_time.sec
                               + feedback.navigation_time.nanosec * 1e-9)
                    remaining = round(feedback.distance_remaining, 1)
                    if remaining != last:
                        last = remaining
                        print(f'  {remaining:.1f} m to go', end='\r')

            result = navigator.getResult()
            if result == TaskResult.SUCCEEDED:
                print(f'Reached {name} in {elapsed:.0f} s            ')
            else:
                print(f'Failed to reach {name}: {result}            ')
                failed = True
                break
    except KeyboardInterrupt:
        navigator.cancelTask()
        failed = True
    finally:
        navigator.destroy_node()
        rclpy.try_shutdown()

    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
