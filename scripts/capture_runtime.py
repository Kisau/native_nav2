#!/usr/bin/env python3
"""Read-only ROS graph/parameter/QoS capture. Never publishes goals or velocities."""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import subprocess
import sys
import yaml

NODES = ('controller_server', 'planner_server', 'amcl', 'velocity_relay',
         'wheeltec_uart_bridge', 'bt_navigator', 'local_costmap/local_costmap',
         'global_costmap/global_costmap', 'robot_state_publisher')
TOPICS = ('/nav2_cmd_vel', '/cmd_vel', '/odom', '/amcl_pose', '/plan',
          '/velocity_relay/diagnostics', '/tf', '/tf_static', '/x10/scan',
          '/rosout', '/local_costmap/costmap', '/global_costmap/costmap', '/navigate_to_pose/_action/status', '/imu/data_raw')


def capture(root):
    if os.environ.get('ROS_DISTRO') != 'foxy':
        raise RuntimeError('Source the actual Foxy workspaces first')
    if not Path(root).is_dir():
        raise ValueError('Existing run directory required')
    out = Path(root)/('runtime_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    out.mkdir(parents=True, exist_ok=False)
    manifest = dict(start_utc=datetime.now(timezone.utc).isoformat(),
                    environment={k: os.environ.get(k) for k in ('ROS_DISTRO', 'ROS_DOMAIN_ID',
                        'ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION', 'AMENT_PREFIX_PATH')}, results={})
    failed = []
    commands = [('node_list', ['ros2', 'node', 'list']),
                ('bag_help', ['ros2', 'bag', 'record', '--help'])]
    commands += [('params_'+n.replace('/', '_'), ['ros2', 'param', 'dump', '/'+n, '--print']) for n in NODES]
    commands += [('qos_'+t.strip('/').replace('/', '_'), ['ros2', 'topic', 'info', t, '--verbose']) for t in TOPICS]
    for name, cmd in commands:
        print('Read-only capture: '+name, flush=True)
        try:
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=25)
            stdout, stderr, code = result.stdout, result.stderr, result.returncode
            valid = code == 0
            if name.startswith('params_'):
                parsed = yaml.safe_load(stdout)
                valid = valid and isinstance(parsed, dict) and bool(parsed)
            if name.startswith('qos_'):
                valid = valid and 'Publisher count: 0' not in stdout and 'Reliability:' in stdout
            (out/(name+('.yaml' if name.startswith('params_') else '.txt'))).write_text(stdout)
            (out/(name+'.stderr.txt')).write_text(stderr)
            manifest['results'][name] = dict(command=cmd, returncode=code, valid=valid)
            if not valid:
                failed.append(name)
        except (OSError, subprocess.TimeoutExpired, yaml.YAMLError) as exc:
            failed.append(name); manifest['results'][name] = dict(command=cmd, error=str(exc), valid=False)
    manifest['failed'] = failed
    manifest['end_utc'] = datetime.now(timezone.utc).isoformat()
    (out/'manifest.json').write_text(json.dumps(manifest, indent=2))
    print(str(out))
    if failed:
        print('Incomplete evidence; inspect before testing: '+', '.join(failed), file=sys.stderr)
    return 1 if failed else 0


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__); p.add_argument('run_directory')
    sys.exit(capture(p.parse_args().run_directory))
