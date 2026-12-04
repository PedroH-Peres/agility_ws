#!/usr/bin/env python3
"""
Swerve drive inverse kinematics: /cmd_vel -> steering angles and
wheel speeds for steering_controller and wheel_controller.

Each wheel at (x_i, y_i) from the base center must move with
    v_i = (vx - wz * y_i,  vy + wz * x_i)
so its steering angle is atan2(v_iy, v_ix) and its rolling speed is
|v_i| / wheel_radius. Steering is limited to +/- pi/2, so an angle
outside that range is flipped by pi and the wheel spins backwards.
Without a recent command the wheels stop and keep their angle.
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


# Command order shared with controllers.yaml
WHEELS = ['fl', 'fr', 'bl', 'br']


class SwerveKinematics(Node):

    def __init__(self):

        super().__init__('swerve_kinematics')

        # Defaults from swerve_description/config/chassis_version_6.0.yaml
        self.declare_parameter('wheel_radius', 0.075)
        self.declare_parameter('wheelbase', 0.42)
        self.declare_parameter('track_width', 0.547)
        self.declare_parameter('steering_limit', math.pi / 2)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('rate', 50.0)

        self.radius = self.get_parameter('wheel_radius').value
        half_base = self.get_parameter('wheelbase').value / 2.0
        half_track = self.get_parameter('track_width').value / 2.0
        self.limit = self.get_parameter('steering_limit').value
        self.timeout = self.get_parameter('cmd_timeout').value

        self.positions = {
            'fl': (half_base, half_track),
            'fr': (half_base, -half_track),
            'bl': (-half_base, half_track),
            'br': (-half_base, -half_track),
        }

        self.angles = {wheel: 0.0 for wheel in WHEELS}
        self.cmd = Twist()
        self.last_cmd_time = None

        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)

        self.steering_pub = self.create_publisher(
            Float64MultiArray, 'steering_controller/commands', 10
        )
        self.wheel_pub = self.create_publisher(
            Float64MultiArray, 'wheel_controller/commands', 10
        )

        rate = self.get_parameter('rate').value
        self.create_timer(1.0 / rate, self.update)

        self.get_logger().info(
            f'radius {self.radius} m, wheelbase {2 * half_base} m, '
            f'track {2 * half_track} m'
        )

    def on_cmd(self, msg):
        self.cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def active(self):
        if self.last_cmd_time is None:
            return False
        age = (self.get_clock().now() - self.last_cmd_time).nanoseconds
        return age * 1e-9 < self.timeout

    def wheel_command(self, wheel, vx, vy, wz):

        x, y = self.positions[wheel]

        wheel_vx = vx - wz * y
        wheel_vy = vy + wz * x

        speed = math.hypot(wheel_vx, wheel_vy)

        # Nearly stopped: keep the angle instead of snapping to 0
        if speed < 1e-4:
            return self.angles[wheel], 0.0

        angle = math.atan2(wheel_vy, wheel_vx)

        # Fold into the steering range by reversing the wheel
        if angle > self.limit:
            angle -= math.pi
            speed = -speed
        elif angle < -self.limit:
            angle += math.pi
            speed = -speed

        return angle, speed / self.radius

    def update(self):

        if self.active():
            vx = self.cmd.linear.x
            vy = self.cmd.linear.y
            wz = self.cmd.angular.z
        else:
            vx = vy = wz = 0.0

        speeds = []

        for wheel in WHEELS:
            angle, speed = self.wheel_command(wheel, vx, vy, wz)
            self.angles[wheel] = angle
            speeds.append(speed)

        self.steering_pub.publish(
            Float64MultiArray(data=[self.angles[w] for w in WHEELS])
        )
        self.wheel_pub.publish(Float64MultiArray(data=speeds))


def main():

    rclpy.init()
    node = SwerveKinematics()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
