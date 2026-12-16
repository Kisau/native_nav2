import math
import time
from types import SimpleNamespace as S

import pytest
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy

from u_corridor_nav2.patrol_localization import pose_reason, transform_reason
from u_corridor_nav2.patrol_route import load_route, safety_reason
from u_corridor_nav2.patrol_manager import PatrolManager
from u_corridor_nav2.record_navigation_data import Recorder
from u_corridor_nav2.ros_qos import amcl_pose_qos


def valid_route(tmp_path):
    path = tmp_path / 'route.yaml'
    path.write_text(yaml.safe_dump({
        'frame_id': 'map', 'return_home': True,
        'home': {'name': 'start', 'x': 0, 'y': 0, 'yaw': 0},
        'waypoints': [{'name': 'first', 'x': 1, 'y': 2, 'yaw': math.pi / 2}],
    }))
    return path


def test_route_validation(tmp_path):
    path = valid_route(tmp_path)
    route = load_route(path)
    assert route['waypoints'][0]['yaw'] == math.pi / 2
    data = yaml.safe_load(path.read_text())
    data['waypoints'][0]['x'] = float('nan')
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='finite'):
        load_route(path)
    data['waypoints'][0]['x'] = 1
    data['waypoints'][0]['name'] = 'start'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='unique'):
        load_route(path)


def test_route_requires_return_home(tmp_path):
    path = valid_route(tmp_path)
    data = yaml.safe_load(path.read_text())
    data['return_home'] = False
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='return_home'):
        load_route(path)


def test_safety_reason_preflight_and_moving():
    assert safety_reason({'control_reasons': ['command_timeout', 'invalid_command']}) == ''
    assert safety_reason({'control_reasons': ['scan_timeout']}) == 'scan_timeout'
    assert safety_reason({'control_reasons': ['publisher_conflict']}) == 'publisher_conflict'
    assert safety_reason({'control_reasons': ['surrounding_obstacle']}) == 'surrounding_obstacle'
    assert safety_reason({'control_reasons': ['command_timeout']}, in_motion=True) == 'command_timeout'
    assert safety_reason({'control_reasons': [], 'safety_stopped': True}, in_motion=True) == 'unclassified_safety_stop'


def test_patrol_sequence_and_return_home(tmp_path):
    route = load_route(valid_route(tmp_path))
    class FakeManager:
        def __init__(self):
            self.route = route
            self.visited = []
            self.events = []
        def visit(self, point):
            self.visited.append(point['name'])
            return 'succeeded', ''
        def event(self, **data):
            self.events.append(data)
        def cancel_active(self):
            pass
        def get_logger(self):
            class Logger:
                def info(self, message): pass
                def error(self, message): pass
            return Logger()
    manager = FakeManager()
    assert PatrolManager.run(manager)
    assert manager.visited == ['first', 'start']
    assert manager.events[-1]['goal_success_rate'] == 1.0


def test_patrol_stops_on_failed_goal(tmp_path):
    route = load_route(valid_route(tmp_path))
    class FakeManager:
        def __init__(self):
            self.route = route
            self.visited = []
            self.events = []
        def visit(self, point):
            self.visited.append(point['name'])
            return 'safety_stopped', 'surrounding_obstacle'
        def event(self, **data):
            self.events.append(data)
        def cancel_active(self):
            pass
        def get_logger(self):
            class Logger:
                def info(self, message): pass
                def error(self, message): pass
            return Logger()
    manager = FakeManager()
    assert not PatrolManager.run(manager)
    assert manager.visited == ['first']
    assert manager.events[-1]['status'] == 'stopped'


def localization_messages(now=100.0):
    pose = PoseWithCovarianceStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp.sec = 20  # cached historical estimate while stationary
    pose.pose.pose.position.x = 6.45
    pose.pose.pose.orientation.w = 1.0
    pose.pose.covariance[0] = 0.23
    pose.pose.covariance[7] = 0.16
    pose.pose.covariance[35] = 0.06
    transform = TransformStamped()
    transform.header.frame_id = 'map'
    transform.child_frame_id = 'base_link'
    transform.header.stamp.sec = int(now)
    transform.transform.translation.x = 6.45
    transform.transform.rotation.w = 1.0
    return pose, transform


def test_cached_amcl_pose_uses_source_stamp_and_fresh_tf():
    pose, transform = localization_messages()
    assert transform_reason(transform, 100.0) == ''
    assert pose_reason(pose, transform, 100.0) == ''
    assert pose.header.stamp.sec == 20  # reception never rewrites the source stamp
    transform.header.stamp.sec = 95
    assert transform_reason(transform, 100.0) == 'tf_stale'


def test_cached_pose_requires_quality_and_agreement():
    pose, transform = localization_messages()
    pose.pose.covariance[0] = float('nan')
    assert pose_reason(pose, transform, 100.0) == 'amcl_uncertain'
    pose.pose.covariance[0] = 0.23
    transform.transform.translation.x = 8.0
    assert pose_reason(pose, transform, 100.0) == 'amcl_tf_mismatch'
    transform.transform.translation.x = 6.45
    pose.header.frame_id = 'odom'
    assert pose_reason(pose, transform, 100.0) == 'amcl_not_initialized'


def test_preflight_checks_all_sources_without_new_amcl_message():
    pose, transform = localization_messages()
    now = time.monotonic()
    class Buffer:
        def lookup_transform(self, target, source, stamp):
            assert (target, source) == ('map', 'base_link')
            return transform
    manager = S(request_lifecycle=lambda: None, lifecycle_time=now,
                amcl_active=True, scan_time=now, odom_time=now,
                scan_source_time=100.0, odom_source_time=100.0,
                scan_valid=True, odom_valid=True, pose=pose,
                tf_buffer=Buffer(), diagnostic_time=now,
                diagnostic={'control_reasons': ['command_timeout']},
                get_clock=lambda: S(now=lambda: S(nanoseconds=100_000_000_000)))
    assert PatrolManager.current_safety_reason(manager) == ''
    manager.scan_source_time = 90.0
    assert PatrolManager.current_safety_reason(manager) == 'scan_timeout'
    manager.scan_source_time = 100.0
    manager.amcl_active = False
    assert PatrolManager.current_safety_reason(manager) == 'amcl_inactive'


def test_amcl_qos_and_recorder_source_stamp():
    qos = amcl_pose_qos()
    assert qos.depth == 1
    assert qos.reliability == ReliabilityPolicy.RELIABLE
    assert qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
    pose, _ = localization_messages()
    captured = []
    fake = S(emit=lambda event, data, header: captured.append((event, header.stamp.sec)))
    Recorder.amcl(fake, pose)
    assert captured == [('amcl', 20)]
