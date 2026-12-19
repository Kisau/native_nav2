from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('u_corridor_nav2'))
    patrol = Path(get_package_share_directory('u_corridor_patrol'))
    bridge = Path(get_package_share_directory('wheeltec_uart_bridge'))
    lidar = Path(get_package_share_directory('lslidar_driver'))
    description = (patrol / 'urdf' / 'four_wheel_diff_bs_robot.urdf').read_text()
    params = LaunchConfiguration('params_file')
    map_yaml = LaunchConfiguration('map')
    # Nav2 speed is isolated while planning and localization are being checked.
    safe_velocity = [('cmd_vel', '/nav2_cmd_vel')]
    nav_nodes = [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[params, {'yaml_filename': map_yaml}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl',
             output='screen', parameters=[params]),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             output='screen', parameters=[params], remappings=safe_velocity),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[params]),
        Node(package='nav2_recoveries', executable='recoveries_server', name='recoveries_server',
             output='screen', parameters=[params], remappings=safe_velocity),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[params, {
                 'default_bt_xml_filename': LaunchConfiguration('bt_xml')}]),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower',
             name='waypoint_follower', output='screen', parameters=[params]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': False, 'autostart': True,
                          'node_names': ['map_server', 'amcl', 'controller_server',
                                         'planner_server', 'recoveries_server',
                                         'bt_navigator', 'waypoint_follower']}]),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(share / 'maps' / 'map_20261212_034225.yaml')),
        DeclareLaunchArgument('params_file', default_value=str(share / 'config' / 'nav2_dwb_speed_matched.yaml')),
        DeclareLaunchArgument('bridge_params', default_value=str(bridge / 'config' / 'real_robot.yaml')),
        DeclareLaunchArgument('start_bridge', default_value='true'),
        DeclareLaunchArgument('bt_xml', default_value=str(share / 'behavior_trees' / 'navigate_with_recovery.xml')),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('record_data', default_value='false'),
        DeclareLaunchArgument('output_dir', default_value='experiments'),
        Node(package='u_corridor_nav2', executable='record_navigation_data',
             parameters=[{'output_dir': LaunchConfiguration('output_dir'),
                          'params_file': params, 'map_file': map_yaml,
                          'bridge_params': LaunchConfiguration('bridge_params'),
                          'bt_xml': LaunchConfiguration('bt_xml'),
                          'enable_motion': LaunchConfiguration('enable_motion'),
                          'start_bridge': LaunchConfiguration('start_bridge')}],
             condition=IfCondition(LaunchConfiguration('record_data'))),
        Node(package='lslidar_driver', executable='lslidar_driver_node',
             namespace='x10', name='lslidar_driver_node', output='screen',
             parameters=[str(lidar / 'config' / 'lslidar_x10.yaml')]),
        Node(package='wheeltec_uart_bridge', executable='wheeltec_uart_bridge_node',
             name='wheeltec_uart_bridge', output='screen',
             parameters=[LaunchConfiguration('bridge_params')],
             condition=IfCondition(LaunchConfiguration('start_bridge'))),
        Node(package='u_corridor_nav2', executable='velocity_relay',
             name='velocity_relay', output='screen', parameters=[params],
             condition=IfCondition(LaunchConfiguration('enable_motion'))),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': description, 'use_sim_time': False}]),
        TimerAction(period=5.0, actions=nav_nodes),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', str(Path(get_package_share_directory('nav2_bringup')) /
                                   'rviz' / 'nav2_default_view.rviz')],
             condition=IfCondition(LaunchConfiguration('use_rviz'))),
    ])
