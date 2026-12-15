"""Forward Nav2 velocity to the base only while sensors are fresh and clear."""

import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class VelocityRelay(Node):
    def __init__(self):
        super().__init__('velocity_relay')
        self.declare_parameter('max_linear_x', 0.08)
        self.declare_parameter('max_angular_z', 0.12)
        self.declare_parameter('min_front_clearance', 0.8)
        self.declare_parameter('min_surrounding_clearance', 0.45)
        self.declare_parameter('sensor_timeout', 0.6)
        self.declare_parameter('command_timeout', 0.4)
        self.declare_parameter('publish_rate', 20.0)
        self.max_linear_x = float(self.get_parameter('max_linear_x').value)
        self.max_angular_z = float(self.get_parameter('max_angular_z').value)
        self.min_front_clearance = float(self.get_parameter('min_front_clearance').value)
        self.min_surrounding_clearance = float(self.get_parameter('min_surrounding_clearance').value)
        self.sensor_timeout = float(self.get_parameter('sensor_timeout').value)
        self.command_timeout = float(self.get_parameter('command_timeout').value)
        rate = float(self.get_parameter('publish_rate').value)
        if min(self.max_linear_x, self.max_angular_z, self.min_front_clearance,
               self.min_surrounding_clearance,
               self.sensor_timeout, self.command_timeout, rate) <= 0:
            raise ValueError('velocity relay parameters must be positive')

        self.scan_time = 0.0
        self.odom_time = 0.0
        self.command_time = 0.0
        self.front_clearance = 0.0
        self.surrounding_clearance = 0.0
        self.command = None
        self.side_distances = {}
        self.diagnostics = self.create_publisher(String, '/velocity_relay/diagnostics', 10)
        self.last_diagnostic = 0.0
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.scan_sub = self.create_subscription(
            LaserScan, '/x10/scan', self.on_scan, qos)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.on_odom, qos)
        self.command_sub = self.create_subscription(
            Twist, '/nav2_cmd_vel', self.on_command, 10)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(1.0 / rate, self.publish_safe_command)
        self.get_logger().info('Velocity relay armed with sensor and command timeouts')

    def on_scan(self, message):
        valid = [(distance, message.angle_min + index * message.angle_increment)
                 for index, distance in enumerate(message.ranges)
                 if math.isfinite(distance)
                 and message.range_min < distance < message.range_max]
        front = [distance for distance, angle in valid if abs(angle) < 0.35]
        self.front_clearance = min(front) if front else 0.0
        self.surrounding_clearance = min((distance for distance, _ in valid),
                                         default=0.0)
        self.side_distances = {name: min((d for d, a in valid if abs(math.atan2(math.sin(a-center), math.cos(a-center))) < 0.785398), default=0.0) for name, center in [('left', math.pi/2), ('right', -math.pi/2), ('rear', math.pi)]}
        self.scan_time = time.monotonic()

    def on_odom(self, message):
        if message.header.frame_id == 'odom' and message.child_frame_id == 'base_link':
            self.odom_time = time.monotonic()

    def on_command(self, message):
        if all(math.isfinite(value) for value in
               (message.linear.x, message.linear.y, message.angular.z)):
            self.command = message
            self.command_time = time.monotonic()
        else:
            self.command = None

    def publish_safe_command(self):
        now = time.monotonic()
        output = Twist()
        if (self.command is not None
                and now - self.scan_time < self.sensor_timeout
                and now - self.odom_time < self.sensor_timeout
                and now - self.command_time < self.command_timeout
                and self.surrounding_clearance >= self.min_surrounding_clearance
                and len(self.get_publishers_info_by_topic('/cmd_vel')) == 1):
            if self.front_clearance >= self.min_front_clearance:
                output.linear.x = max(0.0, min(self.max_linear_x,
                                               self.command.linear.x))
            output.angular.z = max(-self.max_angular_z,
                                   min(self.max_angular_z, self.command.angular.z))
        self.publisher.publish(output)
        if now - self.last_diagnostic >= 0.2:
            stale = {'scan_timeout': now-self.scan_time >= self.sensor_timeout,
                     'odom_timeout': now-self.odom_time >= self.sensor_timeout,
                     'command_timeout': now-self.command_time >= self.command_timeout}
            reasons = [key for key, value in stale.items() if value]
            if self.command is None: reasons.append('no_valid_command')
            if self.surrounding_clearance < self.min_surrounding_clearance: reasons.append('surrounding_obstacle')
            if self.front_clearance < self.min_front_clearance: reasons.append('front_obstacle')
            if len(self.get_publishers_info_by_topic('/cmd_vel')) != 1: reasons.append('publisher_conflict')
            raw = [self.command.linear.x, self.command.angular.z] if self.command else [0.0, 0.0]
            data = dict(stale, front=self.front_clearance, surrounding=self.surrounding_clearance,
                        **self.side_distances, raw_v=raw[0], raw_w=raw[1],
                        output_v=output.linear.x, output_w=output.angular.z,
                        stop_reason=';'.join(reasons) or 'clear',
                        limited=raw != [output.linear.x, output.angular.z])
            message = String(); message.data = json.dumps(data, allow_nan=False)
            self.diagnostics.publish(message)
            self.last_diagnostic = now


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VelocityRelay()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                for _ in range(10):
                    node.publisher.publish(Twist())
                    rclpy.spin_once(node, timeout_sec=0.05)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
