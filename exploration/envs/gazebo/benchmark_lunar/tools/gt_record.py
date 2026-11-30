#!/usr/bin/env python3
"""Ground truth of every rover in the Gazebo world, for the SKiD-SLAM evaluation (tools/eval_fused.py):
python3 gt_record.py OUT_DIR rover1 rover2 ... -> OUT_DIR/<rover>_gt.txt (TUM: t x y z qx qy qz qw, base_link, 10 Hz).
Writes on Ctrl-C (SIGINT) and every 30 s."""
import os, sys, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from rclpy.utilities import remove_ros_args
argv = remove_ros_args(sys.argv); out, rovers = argv[1], argv[2:]
os.makedirs(out, exist_ok=True)
rclpy.init(); n = Node("gt_record", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
rows = {r: [] for r in rovers}
def cb(m, r):
    t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
    if rows[r] and t - rows[r][-1][0] < 0.1: return
    p, q = m.pose.pose.position, m.pose.pose.orientation
    rows[r].append((t, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
for r in rovers: n.create_subscription(Odometry, f"/{r}/gt_odom", lambda m, r=r: cb(m, r), 50)
def save():
    for r in rovers:
        with open(os.path.join(out, f"{r}_gt.txt"), "w") as f:
            f.writelines(" ".join("%.6f" % v for v in row) + "\n" for row in rows[r])
n.create_timer(30.0, save)
try: rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
save()
