#!/usr/bin/env python3
"""ROS 2 (Jazzy): MarsLab IMU (best effort) -> reliable copy for FAST-LIO, whose IMU subscription is reliable
(QoS mismatch: no IMU message would reach it). Parameters: input (/rover/imu), output (/rover/imu_reliable)."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu


class Relay(Node):
    def __init__(self):
        super().__init__('imu_reliable')
        self.pub = self.create_publisher(Imu, self.declare_parameter('output', '/rover/imu_reliable').value, 200)
        self.create_subscription(Imu, self.declare_parameter('input', '/rover/imu').value, self.pub.publish,
                                 QoSProfile(depth=400, reliability=ReliabilityPolicy.BEST_EFFORT))   # 200 Hz in bursts of 4


rclpy.init(); rclpy.spin(Relay())
