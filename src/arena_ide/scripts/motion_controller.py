#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from interface_ide.msg import MotionCommand


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class MotionController(Node):

    def __init__(self):
        super().__init__('motion_controller')

        self.MAX_V = 0.2
        self.MAX_W = 0.8
        self.TURN_RADIUS = 0.4

        self.pose = None
        self.last_odom = 0.0
        self.last_yaw = None
        self.total_yaw = 0.0

        self.active = False
        self.command = 0
        self.target = 0.0

        self.pub = self.create_publisher(
            Twist, '/amr/cmd_vel', 10
        )

        self.create_subscription(
            Odometry, '/amr/odom',
            self.odom_callback, 10
        )

        self.create_subscription(
            MotionCommand, '/amr/command',
            self.command_callback, 10
        )

        self.create_timer(0.02, self.control_loop)

        self.get_logger().info('Motion controller ready')

    def odom_callback(self, msg):

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = math.atan2(
            2.0 * (q.w*q.z + q.x*q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z)
        )

        if self.last_yaw is not None:
            self.total_yaw += wrap(yaw - self.last_yaw)

        self.last_yaw = yaw
        self.pose = (p.x, p.y, yaw)
        self.last_odom = time.monotonic()

    def command_callback(self, msg):

        command, value = msg.data

        if command == 0:
            self.stop('Emergency stop')
            return

        if command not in range(1, 7) or value <= 0:
            self.get_logger().warning('Invalid command')
            return

        if self.pose is None or time.monotonic() - self.last_odom > 1.0:
            self.get_logger().warning('Odometry not ready')
            return

        if self.active:
            self.get_logger().warning('Robot is busy')
            return

        self.command = command

        self.x0, self.y0, self.yaw0 = self.pose
        self.angle0 = self.total_yaw

        if command in (5, 6):
            self.target = math.radians(value)
            duration = self.target / self.MAX_W
        else:
            self.target = value / 100.0
            duration = self.target / self.MAX_V

        self.deadline = time.monotonic() + duration * 3 + 10.0
        self.best_progress = 0.0
        self.last_progress_time = time.monotonic()

        self.active = True

        self.get_logger().info(
            f'Executing [{command}, {value}]'
        )

    def stop(self, reason):

        self.active = False
        self.pub.publish(Twist())
        self.get_logger().info(reason)

    def control_loop(self):

        if not self.active:
            return

        now = time.monotonic()

        if now - self.last_odom > 1.0:
            self.stop('STOP: Odometry timeout')
            return

        if now > self.deadline:
            self.stop('STOP: Motion timeout')
            return

        x, y, yaw = self.pose

        dx = x - self.x0
        dy = y - self.y0

        angle = self.total_yaw - self.angle0

        cmd = Twist()

        # 1 = Forward
        # 2 = Backward
        if self.command in (1, 2):

            direction = 1.0 if self.command == 1 else -1.0

            progress = direction * (
                dx * math.cos(self.yaw0)
                + dy * math.sin(self.yaw0)
            )

            remaining = self.target - progress
            tolerance = 0.005

            speed = min(
                self.MAX_V,
                max(0.025, 1.0 * remaining)
            )

            heading_error = wrap(self.yaw0 - yaw)

            cmd.linear.x = direction * speed

            cmd.angular.z = max(
                -0.3,
                min(0.3, 2.0 * heading_error)
            )

        # 3 = Turn right
        # 4 = Turn left
        elif self.command in (3, 4):

            direction = -1.0 if self.command == 3 else 1.0

            progress = direction * angle * self.TURN_RADIUS

            remaining = self.target - progress
            tolerance = 0.005

            speed = min(
                self.MAX_V,
                max(0.025, 1.0 * remaining)
            )

            cmd.linear.x = speed

            cmd.angular.z = (
                direction * speed / self.TURN_RADIUS
            )

        # 5 = Rotate right
        # 6 = Rotate left
        else:

            direction = -1.0 if self.command == 5 else 1.0

            progress = direction * angle
            remaining = self.target - progress
            tolerance = math.radians(1.0)

            cmd.angular.z = direction * min(
                self.MAX_W,
                max(0.05, 1.5 * remaining)
            )

        if remaining <= tolerance:
            self.stop('DONE: Target reached')
            return

        if progress > self.best_progress + 0.001:
            self.best_progress = progress
            self.last_progress_time = now

        if now - self.last_progress_time > 5.0:
            self.stop('STOP: Robot blocked')
            return

        self.pub.publish(cmd)


def main():

    rclpy.init()
    node = MotionController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
