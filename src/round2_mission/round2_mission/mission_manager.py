"""Accept orders and expose truthful status; autonomous task execution is TODO."""

import json
import math

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import String

from round2_mission.order_validation import validate_order


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        self.declare_parameter('order_topic', '/order/parsed')
        self.declare_parameter('status_topic', '/round2/mission/status')
        self.declare_parameter('status_period', 1.0)
        period = float(self.get_parameter('status_period').value)
        if not math.isfinite(period) or period <= 0:
            raise ValueError('status_period must be finite and positive')
        self.order = None
        self.last_input_error = None
        self.rejected_orders = 0
        self.publisher = self.create_publisher(
            String, self.get_parameter('status_topic').value, 10)
        self.subscription = self.create_subscription(
            String, self.get_parameter('order_topic').value, self.on_order, 10)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(period, self.publish_status, clock=self.steady_clock)
        self.get_logger().info(
            'Mission skeleton ready: validates orders only; navigation and delivery are not implemented.')

    def on_order(self, message):
        try:
            candidate = json.loads(message.data)
            error = validate_order(candidate)
        except (ValueError, TypeError, OverflowError, RecursionError) as exc:
            candidate = None
            error = f'invalid order JSON: {type(exc).__name__}'
        if error:
            self.last_input_error = error
            self.rejected_orders += 1
            self.get_logger().warning(f'Order rejected: {error}')
        else:
            self.order = candidate
            self.last_input_error = None
            self.get_logger().info('Valid order stored. Task execution awaits implementation.')
        self.publish_status()

    def publish_status(self):
        # TODO: add explicit states for localization, navigation, perception,
        # mismatch handling, recovery and delivery; never infer task success here.
        status = {
            'state': 'ORDER_RECEIVED' if self.order is not None else 'WAITING_FOR_ORDER',
            'execution_implemented': False,
            'detail': 'WAITING_FOR_IMPLEMENTATION',
            'order_id': self.order['order_id'] if self.order else None,
            'last_input_error': self.last_input_error,
            'rejected_orders': self.rejected_orders,
        }
        self.publisher.publish(String(data=json.dumps(status, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
