#!/usr/bin/env python3
"""Message counts in a window, per rover: python3 topic_rates.py SECONDS rover rover2 ...
Prints one line per rover: imu, imu_reliable, lidar/points_rt, <rover>_explore/solid/odometry (messages/s).
Used to catch a rover whose odometry chain did not start."""
import sys, time
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile
from rclpy.utilities import remove_ros_args
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2

argv = remove_ros_args(sys.argv)
win, rovers = float(argv[1]), argv[2:]
rclpy.init(); n = rclpy.create_node('topic_rates')
counts = {}
for r in rovers:
    for name, typ, qos in ((f'/{r}/imu', Imu, qos_profile_sensor_data), (f'/{r}/imu_reliable', Imu, QoSProfile(depth=50)),
                           (f'/{r}/lidar/points_rt', PointCloud2, QoSProfile(depth=5)),
                           (f'/{r}_explore/solid/odometry', Odometry, QoSProfile(depth=50))):
        counts[name] = 0
        n.create_subscription(typ, name, lambda m, k=name: counts.__setitem__(k, counts[k] + 1), qos)
t0 = time.time()
while time.time() - t0 < win:
    rclpy.spin_once(n, timeout_sec=0.1)
for r in rovers:
    print(r, ' '.join(f'{k.split("/", 2)[-1]}={counts[k] / win:.1f}' for k in counts if k.startswith(f'/{r}/') or k.startswith(f'/{r}_explore/')))
