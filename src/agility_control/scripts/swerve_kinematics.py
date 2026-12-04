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

The commanded twist is rate limited before the kinematics: the robot's
center of mass sits ~0.53 m high and ~0.16 m behind the front axle, so
braking harder than ~3 m/s^2 tips it forward. A step from +0.3 to
-0.3 m/s in one 20 ms cycle would be ~30 m/s^2.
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
        # Well below the ~3 m/s^2 tipping limit (see module docstring)
        self.declare_parameter('max_linear_accel', 1.0)
        self.declare_parameter('max_angular_accel', 2.0)

        self.radius = self.get_parameter('wheel_radius').value
        half_base = self.get_parameter('wheelbase').value / 2.0
        half_track = self.get_parameter('track_width').value / 2.0
        self.limit = self.get_parameter('steering_limit').value
        self.timeout = self.get_parameter('cmd_timeout').value
        self.max_linear_accel = self.get_parameter('max_linear_accel').value
        self.max_angular_accel = self.get_parameter('max_angular_accel').value

        self.positions = {
            'fl': (half_base, half_track),
            'fr': (half_base, -half_track),
            'bl': (-half_base, half_track),
            'br': (-half_base, -half_track),
        }

        self.angles = {wheel: 0.0 for wheel in WHEELS}
        self.cmd = Twist()
        self.last_cmd_time = None

        # Rate-limited twist actually sent to the wheels
        self.vx = self.vy = self.wz = 0.0
        self.last_update = None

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
            f'track {2 * half_track} m, max accel '
            f'{self.max_linear_accel} m/s^2 {self.max_angular_accel} rad/s^2'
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

    def limit_rate(self, target_vx, target_vy, target_wz):
        """Move the sent twist toward the target within the accel limits."""

        now = self.get_clock().now()

        if self.last_update is None:
            self.last_update = now
            return

        dt = (now - self.last_update).nanoseconds * 1e-9
        self.last_update = now

        # Simulation paused (sim time frozen): keep the current twist
        if dt <= 0.0:
            return

        # Linear: limit the change as a vector so direction changes
        # (e.g. forward to sideways) are bounded too
        dvx = target_vx - self.vx
        dvy = target_vy - self.vy
        change = math.hypot(dvx, dvy)
        max_change = self.max_linear_accel * dt

        if change > max_change:
            dvx *= max_change / change
            dvy *= max_change / change

        self.vx += dvx
        self.vy += dvy

        max_turn = self.max_angular_accel * dt
        self.wz += max(-max_turn, min(max_turn, target_wz - self.wz))

    def update(self):

        if self.active():
            self.limit_rate(
                self.cmd.linear.x, self.cmd.linear.y, self.cmd.angular.z
            )
        else:
            self.limit_rate(0.0, 0.0, 0.0)

        vx, vy, wz = self.vx, self.vy, self.wz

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
