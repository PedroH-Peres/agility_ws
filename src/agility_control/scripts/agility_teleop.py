#!/usr/bin/env python3
"""
Keyboard teleoperation for the simulated Agility robot.

Drives the swerve base through /cmd_vel and jogs the lift, the head
and the grippers through their position controllers. Joint limits
come from /robot_description and the starting targets from
/joint_states, so nothing jumps when the teleop starts.

Run it in its own terminal (it reads the keyboard):
    ros2 run agility_control agility_teleop.py
"""

import math
import select
import sys
import termios
import time
import tty
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String


HELP = """
Agility teleop
--------------------------------------------------------------
 Base (hold)   w/s: forward/back   a/d: left/right   q/e: turn
               space: stop          +/-: base speed
 Lift          r: up    f: down
 Head          i/k: pitch +/-       j/l: yaw left/right
 Grippers      z: left open/close   x: right open/close
 h: help       Ctrl+C: quit
--------------------------------------------------------------
"""

# key -> (vx, vy, wz) direction
BASE_KEYS = {
    'w': (1, 0, 0), 's': (-1, 0, 0),
    'a': (0, 1, 0), 'd': (0, -1, 0),
    'q': (0, 0, 1), 'e': (0, 0, -1),
}

# key -> (joint, step)
JOG_KEYS = {
    'r': ('lift_joint', 0.01),
    'f': ('lift_joint', -0.01),
    'i': ('openarmx_head_pitch_joint', 0.05),
    'k': ('openarmx_head_pitch_joint', -0.05),
    'j': ('openarmx_head_yaw_joint', 0.05),
    'l': ('openarmx_head_yaw_joint', -0.05),
}

# How far a jog target may lead the measured position, so releasing
# the key stops the joint soon instead of running to a far target
MAX_LEAD = {
    'lift_joint': 0.03,
    'openarmx_head_pitch_joint': 0.15,
    'openarmx_head_yaw_joint': 0.15,
}

GRIPPERS = {
    'z': ('left', ['openarmx_left_finger_joint1',
                   'openarmx_left_finger_joint2']),
    'x': ('right', ['openarmx_right_finger_joint1',
                    'openarmx_right_finger_joint2']),
}

# Base keeps moving while key repeats arrive; terminals repeat a held
# key after ~0.5 s, so a shorter hold would stutter
HOLD_TIMEOUT = 0.6


class Teleop(Node):

    def __init__(self):

        super().__init__('agility_teleop')

        self.linear_speed = 0.3
        self.angular_speed = 0.6

        self.limits = {}
        self.positions = {}
        self.targets = {}
        self.gripper_open = {'left': False, 'right': False}

        self.base_dir = (0, 0, 0)
        self.base_until = 0.0

        latched = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.create_subscription(
            String, '/robot_description', self.on_description, latched
        )
        self.create_subscription(
            JointState, '/joint_states', self.on_joint_states, 10
        )

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pubs = {
            'lift': self.create_publisher(
                Float64MultiArray, '/lift_controller/commands', 10),
            'head': self.create_publisher(
                Float64MultiArray, '/head_controller/commands', 10),
            'left': self.create_publisher(
                Float64MultiArray, '/left_gripper_controller/commands', 10),
            'right': self.create_publisher(
                Float64MultiArray, '/right_gripper_controller/commands', 10),
        }

        self.create_timer(0.05, self.publish_base)

    # ----- state -----

    def on_description(self, msg):
        root = ET.fromstring(msg.data)
        for joint in root.findall('joint'):
            limit = joint.find('limit')
            if limit is not None and 'lower' in limit.attrib:
                self.limits[joint.get('name')] = (
                    float(limit.get('lower')), float(limit.get('upper'))
                )

    def on_joint_states(self, msg):
        for name, position in zip(msg.name, msg.position):
            self.positions[name] = position

    def ready(self):
        needed = list(MAX_LEAD) + [j for _, js in GRIPPERS.values()
                                   for j in js]
        return bool(self.limits) and all(
            j in self.positions for j in needed)

    def clamp(self, joint, value):
        lower, upper = self.limits.get(joint, (-math.inf, math.inf))
        return min(max(value, lower), upper)

    # ----- commands -----

    @staticmethod
    def now():
        # Wall time: key repeats are a terminal (real time) effect
        return time.monotonic()

    def drive(self, key):
        self.base_dir = BASE_KEYS[key]
        self.base_until = self.now() + HOLD_TIMEOUT

    def stop(self):
        self.base_dir = (0, 0, 0)
        self.base_until = 0.0

    def publish_base(self):
        twist = Twist()
        if self.now() < self.base_until:
            dx, dy, dz = self.base_dir
            twist.linear.x = dx * self.linear_speed
            twist.linear.y = dy * self.linear_speed
            twist.angular.z = dz * self.angular_speed
        self.cmd_pub.publish(twist)

    def jog(self, key):
        joint, step = JOG_KEYS[key]
        current = self.positions[joint]
        target = self.targets.get(joint, current) + step
        lead = MAX_LEAD[joint]
        target = min(max(target, current - lead), current + lead)
        self.targets[joint] = self.clamp(joint, target)

        if joint == 'lift_joint':
            self.pubs['lift'].publish(
                Float64MultiArray(data=[self.targets[joint]]))
        else:
            pitch = 'openarmx_head_pitch_joint'
            yaw = 'openarmx_head_yaw_joint'
            data = [self.targets.get(pitch, self.positions[pitch]),
                    self.targets.get(yaw, self.positions[yaw])]
            self.pubs['head'].publish(Float64MultiArray(data=data))

    def toggle_gripper(self, key):
        side, joints = GRIPPERS[key]
        self.gripper_open[side] = not self.gripper_open[side]
        _, upper = self.limits.get(joints[0], (0.0, 0.044))
        value = upper * 0.9 if self.gripper_open[side] else 0.0
        self.pubs[side].publish(Float64MultiArray(data=[value, value]))

    def handle_key(self, key):
        if key in BASE_KEYS:
            self.drive(key)
        elif key == ' ':
            self.stop()
        elif key in JOG_KEYS:
            self.jog(key)
        elif key in GRIPPERS:
            self.toggle_gripper(key)
        elif key in ('+', '='):
            self.linear_speed = min(self.linear_speed + 0.05, 1.0)
            self.angular_speed = min(self.angular_speed + 0.1, 2.0)
        elif key in ('-', '_'):
            self.linear_speed = max(self.linear_speed - 0.05, 0.05)
            self.angular_speed = max(self.angular_speed - 0.1, 0.1)
        elif key == 'h':
            print(HELP.replace('\n', '\r\n'), end='\r\n')

    def status(self):
        lift = self.positions.get('lift_joint', 0.0)
        pitch = self.positions.get('openarmx_head_pitch_joint', 0.0)
        yaw = self.positions.get('openarmx_head_yaw_joint', 0.0)
        grip = ' '.join(
            f'{side}:{"open" if is_open else "closed"}'
            for side, is_open in self.gripper_open.items())
        return (f'\rspeed {self.linear_speed:.2f} m/s '
                f'{self.angular_speed:.1f} rad/s | lift {lift:+.3f} m | '
                f'head p {pitch:+.2f} y {yaw:+.2f} | {grip}   ')


def read_key(timeout):
    readable, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if readable else None


def main():

    if not sys.stdin.isatty():
        print('agility_teleop needs an interactive terminal; run it with '
              '"ros2 run agility_control agility_teleop.py"')
        return

    rclpy.init()
    node = Teleop()
    settings = termios.tcgetattr(sys.stdin)

    print(HELP)
    print('Waiting for /robot_description and /joint_states '
          '(is the simulation playing?)...')

    try:
        tty.setcbreak(sys.stdin.fileno())

        started = time.monotonic()
        hinted = False

        while rclpy.ok() and not node.ready():
            rclpy.spin_once(node, timeout_sec=0.1)

            if not hinted and time.monotonic() - started > 15.0:
                hinted = True
                print('Still waiting. Check that the simulation is playing '
                      'and that its terminal and this one both ran '
                      '"source install/setup.bash" after the last build '
                      '(same CYCLONEDDS_URI and ROS_DOMAIN_ID).')

        print('Ready.')

        while rclpy.ok():
            key = read_key(0.02)
            if key == '\x03':
                break
            if key is not None:
                node.handle_key(key.lower() if key.isalpha() else key)
            rclpy.spin_once(node, timeout_sec=0.0)
            sys.stdout.write(node.status())
            sys.stdout.flush()

    except KeyboardInterrupt:
        pass

    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

        # Ctrl+C may already have shut the ROS context down
        if rclpy.ok():
            node.stop()
            node.publish_base()

        print()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
