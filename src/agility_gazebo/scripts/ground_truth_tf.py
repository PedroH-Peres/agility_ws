#!/usr/bin/env python3
"""
Publish a static TF world -> <frame> so the Gazebo ground truth
(/ground_truth/odom, frame world) can be shown in RViz next to the robot's
own estimate. <frame> is the root of the robot's TF tree: odom, or map when
SLAM/localization publishes map -> odom.

The transform is computed once, after the robot has settled: the ground-truth
pose of base_link in world combined with the current <frame> -> base_link
from TF, at the same simulation time. From then on both trajectories start
together and their difference is the estimation error (odometry drift, or
SLAM error with frame map).

Visualization only (launch argument ground_truth_tf:=true).
"""

import numpy as np
import rclpy
import tf2_ros

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from trimesh import transformations as tf


SETTLE_SECONDS = 1.0   # simulation time after the first ground-truth message


def matrix(translation, rotation):
    m = tf.quaternion_matrix([rotation.w, rotation.x, rotation.y, rotation.z])
    m[:3, 3] = [translation.x, translation.y, translation.z]
    return m


class GroundTruthTf(Node):

    def __init__(self):
        super().__init__('ground_truth_tf')

        self.declare_parameter('ground_truth_topic', '/ground_truth/odom')
        self.declare_parameter('frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')

        self.frame = self.get_parameter('frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.broadcaster = tf2_ros.StaticTransformBroadcaster(self)
        self.first_stamp = None
        self.done = False

        self.subscription = self.create_subscription(
            Odometry, self.get_parameter('ground_truth_topic').value,
            self.on_ground_truth, 10)

    def on_ground_truth(self, msg):

        if self.done:
            return

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if self.first_stamp is None:
            self.first_stamp = stamp

        if stamp - self.first_stamp < SETTLE_SECONDS:
            return

        try:
            frame_base = self.buffer.lookup_transform(
                self.frame, self.base_frame, msg.header.stamp).transform
        except tf2_ros.TransformException:
            return   # TF not there yet for this time: try the next message

        pose = msg.pose.pose
        world_base = matrix(pose.position, pose.orientation)
        world_frame = world_base @ np.linalg.inv(
            matrix(frame_base.translation, frame_base.rotation))

        w, x, y, z = tf.quaternion_from_matrix(world_frame)

        transform = TransformStamped()
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = msg.header.frame_id
        transform.child_frame_id = self.frame
        (transform.transform.translation.x,
         transform.transform.translation.y,
         transform.transform.translation.z) = world_frame[:3, 3]
        (transform.transform.rotation.x, transform.transform.rotation.y,
         transform.transform.rotation.z, transform.transform.rotation.w) = (
            x, y, z, w)

        self.broadcaster.sendTransform(transform)
        self.done = True

        # Static TF is latched: stop listening to save CPU
        self.destroy_subscription(self.subscription)
        self.listener.unregister()

        t = transform.transform.translation
        self.get_logger().info(
            f'Published {msg.header.frame_id} -> {self.frame}: '
            f'({t.x:.3f}, {t.y:.3f}, {t.z:.3f})')


def main():
    rclpy.init()
    node = GroundTruthTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
