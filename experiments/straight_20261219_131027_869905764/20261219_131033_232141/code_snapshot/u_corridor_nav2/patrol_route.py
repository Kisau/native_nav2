"""Validate a map-frame patrol route without requiring a running ROS graph."""

import math
from pathlib import Path

import yaml


def load_route(path):
    document = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if not isinstance(document, dict):
        raise ValueError('route must be a YAML mapping')
    if document.get('frame_id', 'map') != 'map':
        raise ValueError('only map-frame routes are supported')
    points = document.get('waypoints')
    if not isinstance(points, list) or not points:
        raise ValueError('waypoints must contain at least one goal')
    if document.get('return_home', True) is not True:
        raise ValueError('return_home must be true for a complete patrol')

    def parse_point(value, label):
        if not isinstance(value, dict):
            raise ValueError('{} must be a mapping'.format(label))
        if set(value) != {'name', 'x', 'y', 'yaw'}:
            raise ValueError('{} requires exactly name, x, y, yaw'.format(label))
        name = value['name']
        if not isinstance(name, str) or not name.strip():
            raise ValueError('{} name must be nonempty'.format(label))
        coordinates = []
        for key in ('x', 'y', 'yaw'):
            number = value[key]
            if isinstance(number, bool) or not isinstance(number, (float, int)) or not math.isfinite(number):
                raise ValueError('{} {} must be a finite number'.format(label, key))
            coordinates.append(float(number))
        return dict(name=name.strip(), x=coordinates[0], y=coordinates[1], yaw=coordinates[2])

    home = parse_point(document.get('home'), 'home')
    waypoints = [parse_point(point, 'waypoint {}'.format(i + 1))
                 for i, point in enumerate(points)]
    names = [home['name']] + [point['name'] for point in waypoints]
    if len(names) != len(set(names)):
        raise ValueError('home and waypoint names must be unique')
    return {'home': home, 'waypoints': waypoints, 'frame_id': 'map', 'return_home': True}


def safety_reason(diagnostic, in_motion=False):
    """Return a reason requiring the patrol to stop, or an empty string.

    A missing Nav2 command is expected before the first action goal.
    """
    if not isinstance(diagnostic, dict):
        return 'invalid_diagnostic'
    reasons = diagnostic.get('control_reasons', [])
    if not isinstance(reasons, list):
        return 'invalid_diagnostic'
    critical = ('scan_timeout', 'odom_timeout', 'publisher_conflict',
                'invalid_scan', 'front_scan_missing', 'surrounding_obstacle')
    for reason in critical:
        if reason in reasons:
            return reason
    if 'front_obstacle' in reasons:
        return 'front_obstacle'
    if in_motion and 'invalid_command' in reasons:
        return 'invalid_command'
    if in_motion and 'command_timeout' in reasons:
        return 'command_timeout'
    if diagnostic.get('safety_stopped') and in_motion and not reasons:
        return 'unclassified_safety_stop'
    return ''
