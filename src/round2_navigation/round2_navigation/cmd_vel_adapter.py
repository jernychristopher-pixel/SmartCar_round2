"""Adapt selected Twist commands to the official Humble TwistStamped input."""

import math
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .limits import fresh_command, limit_command


class CmdVelAdapter(Node):
    def __init__(self):
        super().__init__('cmd_vel_adapter')
        defaults = {
            'input_topic': '/round2/cmd_vel',
            'output_topic': '/cmd_vel',
            'frame_id': 'base_footprint',
            'publish_rate': 20.0,
            'command_timeout': 0.5,
            'forward_limit': 0.30,
            'reverse_limit': 0.15,
            'minimum_turning_radius': 0.60,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.settings = {name: self.get_parameter(name).value for name in defaults}
        for name in ('publish_rate', 'command_timeout', 'forward_limit',
                     'reverse_limit', 'minimum_turning_radius'):
            value = self.settings[name]
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')
        self.command = (0.0, 0.0)
        self.received_at = None
        self.publisher = self.create_publisher(
            TwistStamped, self.settings['output_topic'], 1)
        self.subscription = self.create_subscription(
            Twist, self.settings['input_topic'], self.receive, 1)
        # The watchdog must keep running even if /clock is paused or absent.
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(
            1.0 / self.settings['publish_rate'], self.tick, clock=self.steady_clock)
        self.get_logger().info(
            'Velocity adapter ready; waiting for commands. No autonomous motion is generated.')

    def receive(self, message):
        values = (message.linear.x, message.linear.y, message.linear.z,
                  message.angular.x, message.angular.y, message.angular.z)
        if not all(math.isfinite(value) for value in values):
            self.command = (0.0, 0.0)
            self.received_at = None
            self.publish_command(self.command)
            return
        self.command = limit_command(
            message.linear.x, message.angular.z,
            self.settings['forward_limit'], self.settings['reverse_limit'],
            self.settings['minimum_turning_radius'])
        self.received_at = time.monotonic()

    def tick(self):
        self.publish_command(fresh_command(
            self.command, self.received_at, time.monotonic(),
            self.settings['command_timeout']))

    def publish_command(self, command):
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.settings['frame_id']
        message.twist.linear.x, message.twist.angular.z = command
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CmdVelAdapter()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.publish_command((0.0, 0.0))
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
