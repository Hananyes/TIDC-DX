#!/usr/bin/env python3
"""KHUSUS SIMULASI: map -> odom dihitung dari posisi asli robot di Gazebo."""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import (Buffer, TransformBroadcaster, TransformException,
                     TransformListener)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def map_to_odom(truth, odom):
    """truth = map->base_link, odom = odom->base_link, masing-masing (x, y, yaw)."""
    yaw = truth[2] - odom[2]
    c, s = math.cos(yaw), math.sin(yaw)
    return (truth[0] - (c * odom[0] - s * odom[1]),
            truth[1] - (s * odom[0] + c * odom[1]),
            math.atan2(math.sin(yaw), math.cos(yaw)))


class TruthLocalization(Node):

    def __init__(self):
        super().__init__('truth_localization')
        self.buffer = Buffer()
        TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(
            Odometry, '/amr/ground_truth', self.on_truth, 10)

    def on_truth(self, msg):
        try:
            t = self.buffer.lookup_transform('odom', 'base_link', Time())
        except TransformException:
            return
        p = msg.pose.pose
        x, y, yaw = map_to_odom(
            (p.position.x, p.position.y, yaw_of(p.orientation)),
            (t.transform.translation.x, t.transform.translation.y,
             yaw_of(t.transform.rotation)))

        out = TransformStamped()
        # sedikit ke depan, sama seperti transform_tolerance pada AMCL
        out.header.stamp = (Time.from_msg(msg.header.stamp)
                            + Duration(seconds=0.1)).to_msg()
        out.header.frame_id = 'map'
        out.child_frame_id = 'odom'
        out.transform.translation.x = x
        out.transform.translation.y = y
        out.transform.rotation.z = math.sin(yaw / 2.0)
        out.transform.rotation.w = math.cos(yaw / 2.0)
        self.broadcaster.sendTransform(out)


def main():
    rclpy.init()
    node = TruthLocalization()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
