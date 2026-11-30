"""Monitor input availability without generating fabricated perception results."""

import json
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String


class SensorMonitor(Node):
    def __init__(self):
        super().__init__('sensor_monitor')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('status_topic', '/round2/perception/status')
        self.declare_parameter('stale_timeout', 2.0)
        self.declare_parameter('status_period', 1.0)
        self.timeout = float(self.get_parameter('stale_timeout').value)
        period = float(self.get_parameter('status_period').value)
        if not all(math.isfinite(v) and v > 0 for v in (self.timeout, period)):
            raise ValueError('stale_timeout and status_period must be finite and positive')
        self.last_received = {'image': None, 'camera_info': None, 'scan': None}
        self.counts = dict.fromkeys(self.last_received, 0)
        self.topics = {}
        self.subscriptions_kept = []
        for key, message_type in [('image', Image), ('camera_info', CameraInfo), ('scan', LaserScan)]:
            topic = self.get_parameter(key + '_topic').value
            self.topics[key] = topic
            self.subscriptions_kept.append(self.create_subscription(
                message_type, topic, lambda _msg, name=key: self.on_sensor(name),
                qos_profile_sensor_data))
        self.publisher = self.create_publisher(
            String, self.get_parameter('status_topic').value, 10)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(period, self.publish_status, clock=self.steady_clock)
        self.get_logger().info(
            'Sensor monitor ready: no detector, OCR or visual obstacle projection is implemented.')

    def on_sensor(self, name):
        self.last_received[name] = time.monotonic()
        self.counts[name] += 1

    def publish_status(self):
        now = time.monotonic()
        sensors = {}
        for name, received in self.last_received.items():
            age = None if received is None else now - received
            sensors[name] = {
                'topic': self.topics[name],
                'ever_received': received is not None,
                'fresh': age is not None and age <= self.timeout,
                'age_wall_seconds': None if age is None else round(age, 3),
                'messages_received': self.counts[name],
            }
        # TODO: add separate detection/OCR/projection nodes after model and
        # camera calibration validation. Message receipt is not perception success.
        payload = {
            'inference_implemented': False,
            'all_inputs_fresh': all(value['fresh'] for value in sensors.values()),
            'sensors': sensors,
        }
        self.publisher.publish(String(data=json.dumps(payload)))


def main(args=None):
    rclpy.init(args=args)
    node = SensorMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
