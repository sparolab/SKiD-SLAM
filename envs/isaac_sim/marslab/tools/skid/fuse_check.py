"""Compare fused pose (odometry_map) with GT for robot1 (rover2) and robot2 (rover3). Prints error per robot or "none"."""
import math, sys, rclpy
from nav_msgs.msg import Odometry
rclpy.init(); n = rclpy.create_node("fuse_check"); last = {}
for t in ["/robot1/skid_slam/mapping/odometry_map", "/robot2/skid_slam/mapping/odometry_map", "/rover2/GT_Trajectory", "/rover3/GT_Trajectory"]:
    n.create_subscription(Odometry, t, lambda m, t=t: last.__setitem__(t, (m.pose.pose.position.x, m.pose.pose.position.y)), 10)
end = n.get_clock().now().nanoseconds + 10e9
while n.get_clock().now().nanoseconds < end: rclpy.spin_once(n, timeout_sec=0.2)
out = []
for i, r in [(1, "rover2"), (2, "rover3")]:
    f, g = last.get(f"/robot{i}/skid_slam/mapping/odometry_map"), last.get(f"/{r}/GT_Trajectory")
    out.append(f"robot{i} " + ("none" if f is None or g is None else "%.1f" % math.hypot(f[0]-g[0], f[1]-g[1])))
print(" | ".join(out))
