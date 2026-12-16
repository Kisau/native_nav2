import importlib.util
import csv
import copy
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace as S
import yaml
from u_corridor_nav2.velocity_relay import VelocityRelay, decide_velocity, scan_clearances
from geometry_msgs.msg import Twist

class Publisher:
    def publish(self,m): self.message=m

def relay():
    n=S(command=Twist(),scan_time=100.,odom_time=100.,command_time=100.,sensor_timeout=.6,command_timeout=.4,surrounding_clearance=1.,min_surrounding_clearance=.4,front_clearance=1.,min_front_clearance=.65,max_linear_x=.1,max_angular_z=.12,publisher=Publisher(),last_diagnostic=float('inf'),side_distances={'left':1.,'right':1.,'rear':1.})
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
        if path.name.startswith('nav2_dwb_030_'):
            assert d['controller_server']['ros__parameters']['FollowPath']['max_vel_x']==.3
            assert d['velocity_relay']['ros__parameters']['max_linear_x']==.3
        else:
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
    bad=Twist();bad.linear.y=.01;VelocityRelay.on_command(n,bad)
    assert n.command is None

def test_diagnostics(monkeypatch):
    import json
    monkeypatch.setattr('u_corridor_nav2.velocity_relay.time.monotonic',lambda:100.)
    n=relay();n.side_distances={'left':1.,'right':1.,'rear':1.};n.diagnostics=Publisher();n.last_diagnostic=0.
    n.command.linear.x=.12
    VelocityRelay.publish_safe_command(n)
    d=json.loads(n.diagnostics.message.data)
    assert d['limited'] and d['output_v']==.1 and d['stop_reason']=='clear'
    assert d['control_reasons']==['speed_limited']

def test_policy_edge_cases():
    c=dict(front=1., surrounding=1., left=1., right=1., rear=1.)
    stale=dict(scan_timeout=False, odom_timeout=False, command_timeout=False)
    def run(v,w): return decide_velocity(v,w,c,stale,1,.1,.12,.65,.4)
    assert run(-.1,0)['reverse_blocked'] and run(-.1,0)['v']==0
    assert run(.2,.2)['speed_limited'] and run(.2,.2)['w']==.12
    assert run(float('nan'),0)['reasons']==['invalid_command']
    assert decide_velocity(.1,0,c,stale,2,.1,.12,.65,.4)['v']==0
    c['surrounding']=.39
    assert run(.1,.1)['w']==0
    c['surrounding']=1.;c['front']=.6
    assert run(.1,.1)['v']==0 and run(.1,.1)['w']==.1
    c['front']=0
    assert run(.1,.1)['w']==0

def test_empty_scan_and_bad_metadata():
    scan=S(ranges=[],angle_min=0.,angle_increment=.1,range_min=.1,range_max=10.)
    assert scan_clearances(scan)['surrounding']==0
    scan.ranges=[float('nan'),float('inf'),0.]
    assert scan_clearances(scan)['front']==0
    scan.angle_increment=0
    assert scan_clearances(scan)['surrounding']==0

def test_candidate_configs_and_recovery_tree():
    root=Path('src/u_corridor_nav2')
    source=yaml.safe_load((root/'config/nav2_baseline.yaml').read_text())
    assert source==yaml.safe_load((root/'config/nav2_params.yaml').read_text())
    for name in ('speed_matched','prediction','alignment'):
        d=yaml.safe_load((root/'config'/('nav2_dwb_'+name+'.yaml')).read_text())
        speed=d['controller_server']['ros__parameters']['FollowPath']
        assert (speed['max_vel_x'],speed['max_speed_xy'],speed['max_vel_theta'])==(.1,.1,.12)
        assert d['velocity_relay']==source['velocity_relay']
        assert d['recoveries_server']['ros__parameters']['recovery_plugins']==['wait']
        for costmap in ('global_costmap','local_costmap'):
            params=d[costmap][costmap]['ros__parameters']
            if name=='speed_matched':
                assert params['footprint']=="[[0.23, 0.195], [0.23, -0.195], [-0.23, -0.195], [-0.23, 0.195]]"
            else:
                assert params['robot_radius']==.25
            assert 'obstacle_layer' not in params or 'obstacle_layer' in params['plugins']
            assert 'static_layer' not in params or 'static_layer' in params['plugins']
    tree=ET.parse(root/'behavior_trees/navigate_with_recovery.xml')
    assert not tree.findall('.//Spin') and not tree.findall('.//BackUp')
    assert tree.find('.//RecoveryNode').attrib['number_of_retries']=='2'
    baseline=ET.parse(root/'behavior_trees/navigate_with_recovery_baseline.xml')
    assert baseline.find('.//Spin') is not None
    fast=yaml.safe_load((root/'config/nav2_dwb_030_candidate.yaml').read_text())
    drive=yaml.safe_load((root/'config/bridge_030_candidate.yaml').read_text())
    controller=fast['controller_server']['ros__parameters']['FollowPath']
    relay=fast['velocity_relay']['ros__parameters']
    bridge=drive['wheeltec_uart_bridge']['ros__parameters']
    assert (controller['max_vel_x'],controller['max_speed_xy'],controller['max_vel_theta'])==(.3,.3,.3)
    assert (relay['max_linear_x'],relay['max_angular_z'],bridge['max_angular_z'])==(.3,.3,.3)
    assert (relay['min_front_clearance'],relay['min_surrounding_clearance'])==(.65,.4)
    straight=yaml.safe_load((root/'config/nav2_dwb_030_straight_candidate.yaml').read_text())
    tuned=straight['controller_server']['ros__parameters']['FollowPath']
    assert (tuned['PathAlign.scale'],tuned['GoalAlign.scale'])==(16.,12.)
    assert (tuned['PathAlign.forward_point_distance'],tuned['GoalAlign.forward_point_distance'])==(.3,.3)
    normalized=copy.deepcopy(straight)
    normalized_follow=normalized['controller_server']['ros__parameters']['FollowPath']
    for key in ('PathAlign.scale','GoalAlign.scale','PathAlign.forward_point_distance','GoalAlign.forward_point_distance'):
        normalized_follow[key]=controller[key]
    assert normalized==fast

def test_footprint_generator(tmp_path):
    spec=importlib.util.spec_from_file_location('footprint','scripts/generate_footprint.py')
    m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
    source=Path('src/u_corridor_nav2/config/nav2_dwb_speed_matched.yaml')
    values=dict(front=.3,rear=.2,left=.25,right=.25)
    try:
        m.generate(source,source,values)
        assert False
    except ValueError: pass
    target=tmp_path/'candidate.yaml'
    m.generate(source,target,values)
    d=yaml.safe_load(target.read_text())
    for name in ('global_costmap','local_costmap'):
        p=d[name][name]['ros__parameters']
        assert 'robot_radius' not in p and '[0.3, 0.25]' in p['footprint']

def test_synthetic_analysis_metrics(tmp_path):
    spec=importlib.util.spec_from_file_location('analysis','scripts/analyze_navigation_data.py')
    m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
    file=tmp_path/'events.csv'
    with file.open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=['receive_time','source_time','event','frame','data'])
        writer.writeheader()
        def row(t,event,data,frame=''):
            writer.writerow(dict(receive_time=t,source_time=t,event=event,frame=frame,data=json.dumps(data)))
        row(0,'global_path',{'points':[[0,0],[1,0]]},'map')
        row(1,'amcl',{'x':.5,'y':.2},'map');row(2,'amcl',{'x':.7,'y':-.2},'map')
        row(1,'odom',{'x':0,'y':0,'v':0,'w':0});row(2,'odom',{'x':1,'y':0,'v':0,'w':0})
        for t,w in [(1,.1),(2,-.1),(3,.001),(4,.1)]: row(t,'nav_cmd',{'v':.1,'w':w})
        row(1.5,'diagnostic',{'stop_reason':'command_timeout','raw_v':None,'raw_w':None})
        row(2,'diagnostic',{'stop_reason':'surrounding_obstacle','raw_v':.1,'raw_w':0})
        row(3,'diagnostic',{'stop_reason':'surrounding_obstacle','raw_v':.1,'raw_w':0})
        row(4,'task_start',{'goal_id':'one'});row(6,'task_result',{'goal_id':'one','status':4})
    result=m.analyze(file)
    assert math.isclose(result['tracking_mae'],.2)
    assert math.isclose(result['tracking_rmse'],.2)
    assert result['angular_sign_switches']==2
    assert result['safety_stop_episodes']==1
    assert result['odom_estimated_distance']==1
    assert result['success_rate']==1 and result['completion_times']==[2]
    assert result['tracking_samples']==2
    assert (tmp_path/'analysis/odom_trajectory.png').is_file()

def test_recorder_input_snapshot(tmp_path):
    from u_corridor_nav2.record_navigation_data import snapshot_inputs
    source=tmp_path/'source'; source.mkdir()
    (source/'map.pgm').write_bytes(b'P2\n1 1\n255\n0\n')
    (source/'map.yaml').write_text('image: map.pgm\nresolution: 0.05\n')
    (source/'params.yaml').write_text('controller_server: {}\n')
    run=tmp_path/'run';run.mkdir()
    snapshot_inputs(run,dict(map_file=str(source/'map.yaml'),
                             params_file=str(source/'params.yaml')))
    assert (run/'map.pgm').read_bytes()==(source/'map.pgm').read_bytes()
    assert yaml.safe_load((run/'map_file.yaml').read_text())['image']=='map.pgm'
    assert (run/'params_file.yaml').read_text()==(source/'params.yaml').read_text()
