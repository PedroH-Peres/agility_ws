#!/usr/bin/env python3
"""
Drive the simulated robot along a fixed route of the factory world and
compare the robot's pose estimates with the Gazebo ground truth.

Used to build the map shipped in maps/ and to check SLAM / localization:

    ros2 launch agility_gazebo simulation.launch.py slam:=mapping run:=true
    ros2 run agility_navigation drive_route.py
    ros2 run agility_navigation save_map.py

The route is followed with the ground truth (/ground_truth/odom, Gazebo world
frame), so the motion does not depend on the estimates being tested. Along
the way and at the end it reports the error of
  map -> base_link   (SLAM / localization), when the map frame exists
  odom -> base_link  (odometry, EKF)
against the ground truth. This assumes map = Gazebo world: true for a map
built from the default spawn pose (x=0, y=0, yaw=0), as maps/factory. odom
starts at the spawn pose, so its error is only meaningful when the robot
starts there.
Simulation only.
"""

import argparse
import math
import sys
import time

import rclpy
import tf2_ros

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time


# Factory world, x/y in m (world frame). Around the central aisle, outside
# the fenced high-voltage yard (x > 6), back to the start to close the loop.
ROUTES = {
    'factory': [
        (4.0, 0.0), (4.0, 6.0), (-4.0, 6.0), (-13.8, 6.0), (-13.8, -3.0),
        (-3.0, -3.0), (4.0, -3.0), (4.0, 0.0), (0.0, 0.0)
    ],
    'short': [(3.0, 0.0), (3.0, 3.0), (0.0, 3.0), (0.0, 0.0)],
}

MAX_SPEED = 0.4         # m/s
MAX_TURN = 0.6          # rad/s
REACHED = 0.15          # m
SLOW_DOWN = 0.8         # m from the waypoint where the speed starts to drop


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class RouteDriver(Node):

    def __init__(self, route):
        super().__init__('drive_route', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])

        self.route = list(route)
        self.truth = None
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(
            Odometry, '/ground_truth/odom', self.on_truth, 10)
        self.errors = {'map': [], 'odom': []}

    def on_truth(self, msg):
        self.truth = msg

    def wait_for_truth(self, timeout):
        # Wall time: the simulation clock does not advance while paused
        deadline = time.monotonic() + timeout
        while self.truth is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() > deadline:
                return False
        return True

    def estimate_error(self, frame):
        """Pose error of <frame> -> base_link against the ground truth."""
        msg = self.truth
        try:
            t = self.buffer.lookup_transform(
                frame, 'base_link', Time.from_msg(msg.header.stamp))
        except tf2_ros.TransformException:
            try:   # latest available, if TF lags the ground truth
                t = self.buffer.lookup_transform(frame, 'base_link', Time())
            except tf2_ros.TransformException:
                return None
        p = msg.pose.pose
        tr = t.transform
        dist = math.hypot(tr.translation.x - p.position.x,
                          tr.translation.y - p.position.y)
        dyaw = wrap(yaw_of(tr.rotation) - yaw_of(p.orientation))
        return dist, abs(math.degrees(dyaw))

    def sample(self):
        for frame in self.errors:
            error = self.estimate_error(frame)
            if error is not None:
                self.errors[frame].append(error)

    def step(self, target):
        p = self.truth.pose.pose
        dx, dy = target[0] - p.position.x, target[1] - p.position.y
        dist = math.hypot(dx, dy)
        yaw = yaw_of(p.orientation)

        if dist < REACHED:
            return True

        speed = MAX_SPEED * min(1.0, dist / SLOW_DOWN)
        heading = math.atan2(dy, dx)
        # Swerve base: translate toward the waypoint in any direction while
        # turning to face it, so the lidar looks where the robot goes
        cmd = Twist()
        cmd.linear.x = speed * math.cos(heading - yaw)
        cmd.linear.y = speed * math.sin(heading - yaw)
        if dist > 0.5:
            cmd.angular.z = max(-MAX_TURN, min(
                MAX_TURN, 1.5 * wrap(heading - yaw)))
        self.cmd.publish(cmd)
        return False

    def stop(self):
        self.cmd.publish(Twist())

    def run(self, report_every):
        last_report = 0.0
        for index, target in enumerate(self.route, 1):
            self.get_logger().info(
                f'Waypoint {index}/{len(self.route)}: {target}')
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
                if self.step(target):
                    break
                now = self.get_clock().now().nanoseconds * 1e-9
                if now - last_report >= report_every:
                    last_report = now
                    self.sample()
                    self.log_current()
        self.stop()

    def log_current(self):
        parts = []
        for frame, values in self.errors.items():
            if values:
                d, a = values[-1]
                parts.append(f'{frame}: {d * 100:.1f} cm {a:.1f} deg')
        if parts:
            self.get_logger().info('error vs ground truth  ' + ', '.join(parts))


def summary(errors):
    lines = []
    for frame, values in errors.items():
        if not values:
            lines.append(f'  {frame:4s} -> base_link: no TF')
            continue
        final_d, final_a = values[-1]
        max_d = max(v[0] for v in values)
        max_a = max(v[1] for v in values)
        lines.append(
            f'  {frame:4s} -> base_link: final {final_d * 100:5.1f} cm '
            f'{final_a:4.1f} deg | max {max_d * 100:5.1f} cm {max_a:4.1f} deg')
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--route', default='factory', choices=ROUTES)
    parser.add_argument('--report-every', type=float, default=5.0,
                        help='Simulation seconds between error reports')
    parser.add_argument('--timeout', type=float, default=120.0,
                        help='Seconds to wait for the ground truth')
    args = parser.parse_args()

    rclpy.init()
    node = RouteDriver(ROUTES[args.route])
    try:
        if not node.wait_for_truth(args.timeout):
            sys.exit('No /ground_truth/odom: is the simulation running '
                     '(and playing)?')
        node.run(args.report_every)

        # Let the estimates settle after stopping, then take the final error
        end = node.get_clock().now()
        while (node.get_clock().now() - end).nanoseconds < 2e9:
            rclpy.spin_once(node, timeout_sec=0.05)
        node.sample()
        print('Route finished. Error against the ground truth:')
        print(summary(node.errors))
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
