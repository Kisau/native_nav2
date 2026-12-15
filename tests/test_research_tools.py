import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace as S
import yaml
from u_corridor_nav2.velocity_relay import VelocityRelay
from geometry_msgs.msg import Twist

class Publisher:
    def publish(self,m): self.message=m

def relay():
    n=S(command=Twist(),scan_time=100.,odom_time=100.,command_time=100.,sensor_timeout=.6,command_timeout=.4,surrounding_clearance=1.,min_surrounding_clearance=.4,front_clearance=1.,min_front_clearance=.65,max_linear_x=.1,max_angular_z=.12,publisher=Publisher(),last_diagnostic=float('inf'))
    n.get_publishers_info_by_topic=lambda _: [1]
    return n

def test_relay(monkeypatch):
    monkeypatch.setattr('u_corridor_nav2.velocity_relay.time.monotonic',lambda:100.)
    n=relay();n.command.linear.x=.12;n.command.angular.z=.15
    VelocityRelay.publish_safe_command(n)
    assert n.publisher.message.linear.x==.1 and n.publisher.message.angular.z==.12
    n.front_clearance=.6;VelocityRelay.publish_safe_command(n)
    assert n.publisher.message.linear.x==0 and n.publisher.message.angular.z==.12
    n.surrounding_clearance=.39;VelocityRelay.publish_safe_command(n)
    assert n.publisher.message.angular.z==0
    for key in ['scan_time','odom_time','command_time']:
        n=relay();n.command.linear.x=.1;setattr(n,key,99.)
        VelocityRelay.publish_safe_command(n);assert n.publisher.message.linear.x==0
    n=relay();n.get_publishers_info_by_topic=lambda _:[1,2];n.command.linear.x=.1
    VelocityRelay.publish_safe_command(n);assert n.publisher.message.linear.x==0
    n=relay();n.command.linear.x=-.1;VelocityRelay.publish_safe_command(n)
    assert n.publisher.message.linear.x==0

def test_variants():
    root=Path('src/u_corridor_nav2/config')
    original=yaml.safe_load((root/'nav2_params.yaml').read_text())
    assert original==yaml.safe_load((root/'nav2_baseline.yaml').read_text())
    for path in root.glob('nav2_dwb*.yaml'):
        d=yaml.safe_load(path.read_text())
        assert d['velocity_relay']==original['velocity_relay']
        assert d['controller_server']['ros__parameters']['FollowPath']['max_vel_x']==.1

def test_analysis():
    spec=importlib.util.spec_from_file_location('analysis','scripts/analyze_navigation_data.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
    assert math.isclose(m.segment_error([.5,.2],[[0,0],[1,0]]),.2)

def test_scan_and_invalid_command(monkeypatch):
    monkeypatch.setattr('u_corridor_nav2.velocity_relay.time.monotonic',lambda:100.)
    n=relay()
    scan=S(ranges=[2.,1.,3.,4.],angle_min=-math.pi,angle_increment=math.pi/2,range_min=.1,range_max=10.)
    VelocityRelay.on_scan(n,scan)
    assert n.front_clearance==3. and n.side_distances['left']==4. and n.side_distances['right']==1.
    bad=Twist();bad.linear.x=float('nan');VelocityRelay.on_command(n,bad)
    assert n.command is None

def test_diagnostics(monkeypatch):
    import json
    monkeypatch.setattr('u_corridor_nav2.velocity_relay.time.monotonic',lambda:100.)
    n=relay();n.side_distances={'left':1.,'right':1.,'rear':1.};n.diagnostics=Publisher();n.last_diagnostic=0.
    n.command.linear.x=.12
    VelocityRelay.publish_safe_command(n)
    d=json.loads(n.diagnostics.message.data)
    assert d['limited'] and d['output_v']==.1 and d['stop_reason']=='clear'
