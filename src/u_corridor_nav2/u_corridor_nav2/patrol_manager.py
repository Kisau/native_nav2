"""Sequential Nav2 patrol runner. Never publishes a velocity command."""

import argparse
import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String

from .patrol_route import load_route, safety_reason


class PatrolManager(Node):
    def __init__(self, route, output, goal_timeout, safety_timeout):
        super().__init__('patrol_manager')
        self.route = route
        self.output = Path(output).expanduser().resolve()
        self.output.parent.mkdir(parents=True, exist_ok=True)
        self.goal_timeout = goal_timeout
        self.safety_timeout = safety_timeout
        self.pose_time = 0.0
        self.diagnostic_time = 0.0
        self.diagnostic = None
        self.goal_handle = None
        self.action = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, 10)
        self.create_subscription(String, '/velocity_relay/diagnostics', self.on_diagnostic, 10)

    def on_pose(self, message):
        if message.header.frame_id == 'map':
            self.pose_time = time.monotonic()

    def on_diagnostic(self, message):
        try:
            self.diagnostic = json.loads(message.data)
        except (ValueError, TypeError):
            self.diagnostic = None
        self.diagnostic_time = time.monotonic()

    def event(self, **data):
        with self.output.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(dict(time_utc=datetime.now(timezone.utc).isoformat(), **data),
                                    ensure_ascii=False) + '\n')
            stream.flush()

    def current_safety_reason(self, moving=False):
        now = time.monotonic()
        if now - self.pose_time > 2.0:
            return 'amcl_pose_timeout'
        if now - self.diagnostic_time > 2.0:
            return 'relay_diagnostic_timeout'
        return safety_reason(self.diagnostic, in_motion=moving)

    def preflight(self):
        deadline = time.monotonic() + 30.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            reason = self.current_safety_reason()
            if not reason and self.action.wait_for_server(timeout_sec=0.1):
                return ''
        return self.current_safety_reason() or 'navigate_to_pose_unavailable'

    def wait_future(self, future, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        return future.done()

    def cancel_active(self):
        if self.goal_handle is not None:
            try:
                future = self.goal_handle.cancel_goal_async()
                self.wait_future(future, 5.0)
            except Exception as error:
                self.get_logger().error('Goal cancel failed: {}'.format(error))
            self.goal_handle = None

    def visit(self, point):
        reason = self.preflight()
        if reason:
            return 'preflight_failed', reason
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = point['x']
        goal.pose.pose.position.y = point['y']
        goal.pose.pose.orientation.z = math.sin(point['yaw'] / 2.0)
        goal.pose.pose.orientation.w = math.cos(point['yaw'] / 2.0)
        sent = self.action.send_goal_async(goal)
        if not self.wait_future(sent, 10.0):
            return 'failed', 'goal_ack_timeout'
        handle = sent.result()
        if not handle.accepted:
            return 'failed', 'goal_rejected'
        self.goal_handle = handle
        result = handle.get_result_async()
        goal_started = time.monotonic()
        deadline = time.monotonic() + self.goal_timeout
        blocked_since = None
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if result.done():
                status = result.result().status
                self.goal_handle = None
                if status == GoalStatus.STATUS_SUCCEEDED:
                    return 'succeeded', ''
                return 'failed', 'nav2_status_{}'.format(status)
            if time.monotonic() >= deadline:
                self.cancel_active()
                return 'failed', 'goal_timeout'
            reason = self.current_safety_reason(moving=time.monotonic() - goal_started > 2.0)
            if reason:
                if blocked_since is None:
                    blocked_since = time.monotonic()
                    self.get_logger().warn('Patrol paused by safety: {}'.format(reason))
                if time.monotonic() - blocked_since >= self.safety_timeout:
                    self.cancel_active()
                    return 'safety_stopped', reason
            else:
                blocked_since = None
        self.cancel_active()
        return 'interrupted', 'ros_shutdown'

    def run(self):
        points = self.route['waypoints'] + [self.route['home']]
        started = time.monotonic()
        self.event(event='patrol_start', total_goals=len(points), route=self.route)
        succeeded = 0
        try:
            for index, point in enumerate(points, 1):
                self.get_logger().info('Goal {}/{}: {}'.format(index, len(points), point['name']))
                self.event(event='goal_start', index=index, name=point['name'], point=point)
                goal_started = time.monotonic()
                status, reason = self.visit(point)
                self.event(event='goal_end', index=index, name=point['name'],
                           status=status, reason=reason,
                           duration_sec=round(time.monotonic() - goal_started, 3))
                if status != 'succeeded':
                    self.get_logger().error('Patrol stopped at {}: {} ({})'.format(
                        point['name'], status, reason))
                    break
                succeeded += 1
        finally:
            self.cancel_active()
            complete = succeeded == len(points)
            self.event(event='patrol_end', status='succeeded' if complete else 'stopped',
                       succeeded_goals=succeeded, total_goals=len(points),
                       goal_success_rate=succeeded / len(points),
                       duration_sec=round(time.monotonic() - started, 3))
        return complete


def main():
    parser = argparse.ArgumentParser(description='Run a sequential, guarded Nav2 patrol')
    parser.add_argument('--route', required=True, help='YAML route file')
    parser.add_argument('--check', action='store_true', help='validate route only; no ROS nodes')
    parser.add_argument('--arm', action='store_true', help='permit sending navigation goals')
    parser.add_argument('--output', default='experiments/patrol_runs.jsonl')
    parser.add_argument('--goal-timeout', type=float, default=600.0)
    parser.add_argument('--safety-timeout', type=float, default=5.0)
    args = parser.parse_args()
    try:
        route = load_route(args.route)
        if not math.isfinite(args.goal_timeout) or args.goal_timeout <= 0:
            raise ValueError('goal-timeout must be positive')
        if not math.isfinite(args.safety_timeout) or args.safety_timeout <= 0:
            raise ValueError('safety-timeout must be positive')
    except (OSError, ValueError, yaml.YAMLError) as error:
        parser.error(str(error))
    if args.check:
        print('Route valid: {} waypoints plus return home'.format(len(route['waypoints'])))
        return
    if not args.arm:
        parser.error('add --arm to send navigation goals; use --check first')
    rclpy.init()
    node = PatrolManager(route, args.output, args.goal_timeout, args.safety_timeout)
    try:
        complete = node.run()
    except KeyboardInterrupt:
        node.get_logger().warn('Interrupted by operator; canceling active goal')
        node.cancel_active()
        complete = False
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not complete:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
