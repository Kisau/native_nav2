# Source this file in EACH terminal; this file never launches robot nodes.
source /opt/ros/foxy/setup.bash
source /home/yu/robot_ws/install/setup.bash
source /home/yu/ros2_ws/5floor_newproject/native_foxy/u-corridor-slam/install/setup.bash
source /home/yu/ros2_ws/5floor_newproject/native_foxy/u-corridor-nav2/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=43
