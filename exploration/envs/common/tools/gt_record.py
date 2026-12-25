#!/usr/bin/env python3
"""Ground truth of every rover, for the SKiD-SLAM evaluation (eval_fused.py):
python3 gt_record.py OUT_DIR TOPIC0 TOPIC1 ... -> OUT_DIR/gt_<i>.txt (TUM: t x y z qx qy qz qw, 10 Hz, sim time)
TOPIC<i>: ground-truth odometry of robot i (nav_msgs/Odometry, one world frame for all robots). Writes every 30 s
and on SIGINT."""
import os
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from rclpy.utilities import remove_ros_args

argv = remove_ros_args(sys.argv)
out, topics = argv[1], argv[2:]
os.makedirs(out, exist_ok=True)
rclpy.init()
n = Node('gt_record', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
rows = [[] for _ in topics]


def cb(m, i):
    t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
    if rows[i] and t - rows[i][-1][0] < 0.1:
        return
    p, q = m.pose.pose.position, m.pose.pose.orientation
    rows[i].append((t, p.x, p.y, p.z, q.x, q.y, q.z, q.w))


for i, tp in enumerate(topics):
    n.create_subscription(Odometry, tp, lambda m, i=i: cb(m, i), qos_profile_sensor_data)


def save():
    for i in range(len(topics)):
        with open(os.path.join(out, f'gt_{i}.txt'), 'w') as f:
            f.writelines(' '.join('%.6f' % v for v in r) + '\n' for r in rows[i])


n.create_timer(30.0, save)
try:
    rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
save()
