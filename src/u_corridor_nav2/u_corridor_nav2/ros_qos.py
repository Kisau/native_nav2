"""Shared ROS 2 Foxy QoS profiles."""

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def amcl_pose_qos():
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)
