#!/usr/bin/env python3
"""
Save the map being built by slam_toolbox (slam:=mapping).

Writes two versions of the same map:
  <output>.posegraph / .data   slam_toolbox pose graph, used by
                               slam:=localization
  <output>.yaml / .pgm         occupancy grid image (nav2_map_server
                               format), for Nav2 and for viewing

    ros2 run agility_navigation save_map.py                # maps/factory
    ros2 run agility_navigation save_map.py --name lab
    ros2 run agility_navigation save_map.py --output /tmp/my_map

Without --output the map goes to src/agility_navigation/maps/<name> of the
workspace in the current directory (run it from the workspace root), so it
can be committed. Rebuild (colcon build) to install it.
"""

import argparse
import subprocess
import sys

from pathlib import Path

import rclpy

from rclpy.node import Node
from slam_toolbox.srv import SerializePoseGraph


def default_output(name):

    for folder in (Path.cwd(), *Path.cwd().parents):
        maps = folder / 'src' / 'agility_navigation' / 'maps'
        if maps.is_dir():
            return maps / name

    sys.exit('Source folder src/agility_navigation/maps not found from '
             'the current directory: run from the workspace root or pass '
             '--output <path without extension>')


def serialize_pose_graph(output, timeout):

    rclpy.init()
    node = Node('save_map')

    try:
        client = node.create_client(
            SerializePoseGraph, '/slam_toolbox/serialize_map')

        if not client.wait_for_service(timeout_sec=timeout):
            sys.exit('/slam_toolbox/serialize_map not available: is the '
                     'simulation running with slam:=mapping?')

        future = client.call_async(
            SerializePoseGraph.Request(filename=str(output)))
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)

        if future.result() is None:
            sys.exit('slam_toolbox did not answer the serialize request')

        if not Path(f'{output}.posegraph').is_file():
            sys.exit(f'slam_toolbox did not write {output}.posegraph')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():

    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--name', default='factory',
                        help='Map name in src/agility_navigation/maps '
                             '(default: factory)')
    parser.add_argument('--output',
                        help='Path without extension (overrides --name)')
    parser.add_argument('--timeout', type=float, default=15.0,
                        help='Seconds to wait for slam_toolbox and /map')
    args = parser.parse_args()

    output = (Path(args.output) if args.output
              else default_output(args.name)).expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)

    # slam_toolbox writes the files itself: give it an absolute path
    serialize_pose_graph(output, args.timeout)
    print(f'Pose graph: {output}.posegraph / .data')

    # Occupancy grid from the latched /map topic
    result = subprocess.run([
        'ros2', 'run', 'nav2_map_server', 'map_saver_cli',
        '-f', str(output), '--fmt', 'pgm',
        '--ros-args', '-p', f'save_map_timeout:={args.timeout}'
    ], capture_output=True, text=True)

    if result.returncode != 0 or not Path(f'{output}.yaml').is_file():
        sys.exit('map_saver_cli failed:\n' + result.stdout + result.stderr)

    print(f'Occupancy grid: {output}.yaml / .pgm')


if __name__ == '__main__':
    main()
