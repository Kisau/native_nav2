import math

import pytest
import yaml

from u_corridor_nav2.patrol_route import load_route, safety_reason
from u_corridor_nav2.patrol_manager import PatrolManager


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
