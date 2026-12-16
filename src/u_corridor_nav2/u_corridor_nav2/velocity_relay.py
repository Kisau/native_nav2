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


def scan_clearances(scan):
    """Return conservative sector minima; zero means no usable return."""
    result = dict(front=0.0, left=0.0, right=0.0, rear=0.0,
                  surrounding=0.0)
    if (not all(math.isfinite(v) for v in
                (scan.angle_min, scan.angle_increment, scan.range_min,
                 scan.range_max)) or scan.angle_increment == 0 or
            scan.range_min >= scan.range_max):
        return result
    sectors = {'front': (0.0, 0.35), 'left': (math.pi / 2, math.pi / 4),
               'right': (-math.pi / 2, math.pi / 4),
               'rear': (math.pi, math.pi / 4)}
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min < distance < scan.range_max:
            continue
        angle = scan.angle_min + index * scan.angle_increment
        result['surrounding'] = min(result['surrounding'], distance) if result['surrounding'] else distance
        for name, (center, width) in sectors.items():
            delta = math.atan2(math.sin(angle - center), math.cos(angle - center))
            if abs(delta) < width:
                result[name] = min(result[name], distance) if result[name] else distance
    return result


def decide_velocity(raw_v, raw_w, clearances, stale, publisher_count,
                    max_v, max_w, front_limit, surrounding_limit):
    """Pure safety policy, shared by the node and offline unit tests."""
    reasons = [name for name, expired in stale.items() if expired]
    if publisher_count != 1:
        reasons.append('publisher_conflict')
    if not all(math.isfinite(v) for v in (raw_v, raw_w)):
        reasons.append('invalid_command')
    if clearances['surrounding'] == 0:
        reasons.append('invalid_scan')
    elif clearances['surrounding'] < surrounding_limit:
        reasons.append('surrounding_obstacle')
    if clearances['front'] == 0:
        reasons.append('front_scan_missing')
    elif clearances['front'] < front_limit and raw_v > 0:
        reasons.append('front_obstacle')
    blocked = any(reason != 'front_obstacle' for reason in reasons)
    reverse_blocked = math.isfinite(raw_v) and raw_v < 0
    speed_limited = ((math.isfinite(raw_v) and raw_v > max_v) or
                     (math.isfinite(raw_w) and abs(raw_w) > max_w))
    v = 0.0 if blocked or 'front_obstacle' in reasons else max(0.0, min(max_v, raw_v))
    w = 0.0 if blocked else max(-max_w, min(max_w, raw_w))
    return {'v': v, 'w': w, 'reasons': reasons, 'reverse_blocked': reverse_blocked,
            'speed_limited': speed_limited, 'safety_stopped': blocked or 'front_obstacle' in reasons}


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
        values = (self.max_linear_x, self.max_angular_z, self.min_front_clearance,
                  self.min_surrounding_clearance, self.sensor_timeout,
                  self.command_timeout, rate)
        if not all(math.isfinite(value) and value > 0 for value in values):
            raise ValueError('velocity relay parameters must be finite and positive')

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
        distances = scan_clearances(message)
        self.front_clearance = distances['front']
        self.surrounding_clearance = distances['surrounding']
        self.side_distances = {key: distances[key] for key in ('left', 'right', 'rear')}
        self.scan_time = time.monotonic()

    def on_odom(self, message):
        if message.header.frame_id == 'odom' and message.child_frame_id == 'base_link':
            self.odom_time = time.monotonic()

    def on_command(self, message):
        if all(math.isfinite(value) for value in
               (message.linear.x, message.linear.y, message.linear.z,
                message.angular.x, message.angular.y, message.angular.z)) and all(
                    abs(value) < 1e-6 for value in
                    (message.linear.y, message.linear.z,
                     message.angular.x, message.angular.y)):
            self.command = message
            self.command_time = time.monotonic()
        else:
            self.command = None

    def publish_safe_command(self):
        now = time.monotonic()
        output = Twist()
        stale = {'scan_timeout': now - self.scan_time >= self.sensor_timeout,
                 'odom_timeout': now - self.odom_time >= self.sensor_timeout,
                 'command_timeout': now - self.command_time >= self.command_timeout}
        raw_v = self.command.linear.x if self.command else float('nan')
        raw_w = self.command.angular.z if self.command else float('nan')
        clearances = dict(front=self.front_clearance,
                          surrounding=self.surrounding_clearance, **self.side_distances)
        decision = decide_velocity(raw_v, raw_w, clearances, stale,
                                   len(self.get_publishers_info_by_topic('/cmd_vel')),
                                   self.max_linear_x, self.max_angular_z,
                                   self.min_front_clearance,
                                   self.min_surrounding_clearance)
        output.linear.x, output.angular.z = decision['v'], decision['w']
        self.publisher.publish(output)
        if now - self.last_diagnostic >= 0.2:
            control_reasons = list(decision['reasons'])
            if decision['reverse_blocked']:
                control_reasons.append('reverse_blocked')
            if decision['speed_limited']:
                control_reasons.append('speed_limited')
            data = dict(stale, **clearances,
                        raw_v=raw_v if math.isfinite(raw_v) else None,
                        raw_w=raw_w if math.isfinite(raw_w) else None,
                        output_v=output.linear.x, output_w=output.angular.z,
                        stop_reason=';'.join(decision['reasons']) or 'clear',
                        control_reasons=control_reasons,
                        limited=decision['speed_limited'],
                        speed_limited=decision['speed_limited'],
                        reverse_blocked=decision['reverse_blocked'],
                        safety_stopped=decision['safety_stopped'])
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
