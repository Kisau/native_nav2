"""Event CSV recorder: source stamps and receive stamps remain distinct."""
import csv
import json
import math
import hashlib
import os
import platform
import subprocess
import importlib.util
from pathlib import Path
from datetime import datetime
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path as NavPath
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
from action_msgs.msg import GoalStatusArray
from .ros_qos import amcl_pose_qos


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def snapshot_inputs(directory, metadata):
    """Keep the selected parameters, map YAML and its image with the run."""
    directory = Path(directory)
    for key in ('params_file', 'map_file', 'bridge_params', 'bt_xml'):
        source = Path(metadata.get(key, ''))
        if source.is_file():
            (directory / (key + ('.xml' if key == 'bt_xml' else '.yaml'))).write_bytes(source.read_bytes())
    map_source = Path(metadata['map_file'])
    if map_source.is_file():
        image = yaml.safe_load(map_source.read_text()).get('image')
        if image:
            image_source = Path(image)
            if not image_source.is_absolute():
                image_source = map_source.parent / image_source
            if image_source.is_file():
                (directory / image_source.name).write_bytes(image_source.read_bytes())


def snapshot_versions(directory):
    """Record actual loaded Python sources and checkout state; no guessed clean revision."""
    directory = Path(directory)
    versions = dict(python=platform.python_version(), platform=platform.platform(),
                    environment={k: os.environ.get(k) for k in
                                 ('ROS_DISTRO', 'RMW_IMPLEMENTATION', 'ROS_LOCALHOST_ONLY',
                                  'ROS_DOMAIN_ID', 'AMENT_PREFIX_PATH')}, sources={}, git={})
    for module in ('u_corridor_nav2', 'wheeltec_uart_bridge'):
        spec = importlib.util.find_spec(module)
        if spec is None or spec.origin is None:
            versions['sources'][module] = {'error': 'module not found'}
            continue
        source = Path(spec.origin).resolve().parent
        target = directory / 'code_snapshot' / module
        target.mkdir(parents=True)
        files = {}
        for path in source.glob('*.py'):
            contents = path.read_bytes()
            (target / path.name).write_bytes(contents)
            files[str(path)] = hashlib.sha256(contents).hexdigest()
        versions['sources'][module] = files
        repository = source
        try:
            top = subprocess.run(['git', '-C', str(source), 'rev-parse', '--show-toplevel'],
                                 capture_output=True, text=True, timeout=5)
            if top.returncode == 0:
                repository = Path(top.stdout.strip())
        except (OSError, subprocess.TimeoutExpired):
            pass
        for args, key in [(['rev-parse', 'HEAD'], 'head'), (['status', '--short'], 'status'),
                          (['diff', 'HEAD', '--', 'src', 'scripts', 'tests'], 'diff')]:
            try:
                result = subprocess.run(['git', '-C', str(repository)] + args,
                                        capture_output=True, text=True, timeout=5)
                versions['git'][module + '_' + key] = dict(returncode=result.returncode,
                                                          stdout=result.stdout, stderr=result.stderr)
            except (OSError, subprocess.TimeoutExpired) as exc:
                versions['git'][module + '_' + key] = {'error': str(exc)}
    try:
        result = subprocess.run(['dpkg-query', '-W', 'ros-foxy-*'], capture_output=True,
                                text=True, timeout=5)
        versions['ros_packages'] = result.stdout
    except (OSError, subprocess.TimeoutExpired) as exc:
        versions['ros_packages_error'] = str(exc)
    (directory / 'versions.json').write_text(json.dumps(versions, indent=2))


class Recorder(Node):
    def __init__(self):
        super().__init__('navigation_data_recorder')
        for name, value in [('output_dir','experiments'),('params_file',''),('map_file',''),('bridge_params',''),('bt_xml',''),('enable_motion',False),('start_bridge',True)]:
            self.declare_parameter(name,value)
        directory=Path(self.get_parameter('output_dir').value)/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        directory.mkdir(parents=True,exist_ok=False)
        self.file=(directory/'events.csv').open('w',newline='')
        self.writer=csv.DictWriter(self.file,fieldnames=['receive_time','source_time','event','frame','data'])
        self.writer.writeheader()
        metadata={key:self.get_parameter(key).value for key in ['params_file','map_file','bridge_params','bt_xml','enable_motion','start_bridge']}
        snapshot_inputs(directory, metadata)
        snapshot_versions(directory)
        metadata['input_snapshot_status'] = {key: ('saved' if Path(metadata[key]).is_file() else 'missing') for key in ('params_file', 'map_file', 'bridge_params', 'bt_xml')}
        metadata['clock_notes'] = 'receive_time=recorder ROS clock; source_time=message header; Twist has no source stamp; odom stamp is host UART processing time'
        metadata['effective_parameters'] = 'Run scripts/capture_runtime.py after startup and before goal; file snapshots alone do not prove effective parameters'
        (directory/'metadata.json').write_text(json.dumps(metadata,indent=2))
        self.subs=[]
        self.subscribe(LaserScan,'/x10/scan',self.scan,qos_profile_sensor_data)
        self.subscribe(Odometry,'/odom',self.odom,qos_profile_sensor_data)
        self.subscribe(PoseWithCovarianceStamped,'/amcl_pose',self.amcl,amcl_pose_qos())
        for topic,name in [('/plan','global_path'),('/local_plan','local_path')]:
            self.subscribe(NavPath,topic,lambda m,n=name:self.path(m,n),10)
        for topic,name in [('/nav2_cmd_vel','nav_cmd'),('/cmd_vel','relay_cmd')]:
            self.subscribe(Twist,topic,lambda m,n=name:self.emit(n,{'v':m.linear.x,'w':m.angular.z}),10)
        self.subscribe(String,'/velocity_relay/diagnostics',lambda m:self.emit('diagnostic',json.loads(m.data)),10)
        self.states={}
        self.last_nav_cmd_time=None
        self.subscribe(GoalStatusArray,'/navigate_to_pose/_action/status',self.status,10)
        self.emit('recording_start',metadata)
        self.get_logger().info('Recording events to '+str(directory))

    def subscribe(self,kind,topic,callback,qos):
        self.subs.append(self.create_subscription(kind,topic,callback,qos))

    def emit(self,event,data,header=None):
        source='' if header is None else header.stamp.sec+header.stamp.nanosec/1e9
        receive=self.get_clock().now().nanoseconds/1e9
        if event=='nav_cmd': self.last_nav_cmd_time=receive
        self.writer.writerow(dict(receive_time=receive,source_time=source,event=event,frame=header.frame_id if header else '',data=json.dumps(data,allow_nan=False)))
        self.file.flush()

    def scan(self,m):
        values={}
        for name,center,width in [('front',0.,.35),('left',math.pi/2,math.pi/4),('right',-math.pi/2,math.pi/4),('rear',math.pi,math.pi/4)]:
            ranges=[r for i,r in enumerate(m.ranges) if math.isfinite(r) and m.range_min<r<m.range_max and abs(math.atan2(math.sin(m.angle_min+i*m.angle_increment-center),math.cos(m.angle_min+i*m.angle_increment-center)))<width]
            values[name]=min(ranges) if ranges else None
        self.emit('scan_clearance',values,m.header)

    def odom(self,m):
        p=m.pose.pose
        self.emit('odom',dict(x=p.position.x,y=p.position.y,yaw=yaw(p.orientation),v=m.twist.twist.linear.x,w=m.twist.twist.angular.z,child_frame_id=m.child_frame_id,pose_covariance=list(m.pose.covariance),twist_covariance=list(m.twist.covariance)),m.header)

    def amcl(self,m):
        p=m.pose.pose
        self.emit('amcl',dict(x=p.position.x,y=p.position.y,yaw=yaw(p.orientation),covariance=list(m.pose.covariance)),m.header)

    def path(self,m,name):
        self.emit(name,{'points':[[p.pose.position.x,p.pose.position.y] for p in m.poses]},m.header)

    def status(self,m):
        for s in m.status_list:
            key=bytes(s.goal_info.goal_id.uuid).hex()
            if self.states.get(key)!=s.status:
                stamp=s.goal_info.stamp.sec+s.goal_info.stamp.nanosec/1e9
                now=self.get_clock().now().nanoseconds/1e9
                if s.status==2:
                    self.emit('task_start',dict(goal_id=key,goal_stamp=stamp))
                elif s.status in [4,5,6]:
                    self.emit('task_result',dict(goal_id=key,status=s.status,goal_stamp=stamp,duration_since_last_nav_command=now-self.last_nav_cmd_time if self.last_nav_cmd_time else None))
                self.states[key]=s.status

    def close(self):
        self.emit('recording_end',{})
        self.file.close()


def main(args=None):
    rclpy.init(args=args); node=Recorder()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
