"""Topic rates and a short drive for benchmark_lunar's rovers: python3 rates.py [rover1 ...] (uses /clock for sim time)."""
import sys, time, math, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
rovers = sys.argv[1:] or ['rover1']
rclpy.init(); n = Node('gz_rates'); C = {'clock': []}
for r in rovers:
    C[r] = {'lid': 0, 'imu': 0, 'gt': None, 'w': 0, 'h': 0}
    n.create_subscription(PointCloud2, '/%s/velodyne_points' % r, lambda m, r=r: C[r].update(lid=C[r]['lid'] + 1, w=m.width, h=m.height), qos_profile_sensor_data)
    n.create_subscription(Imu, '/%s/imu/data' % r, lambda m, r=r: C[r].update(imu=C[r]['imu'] + 1), qos_profile_sensor_data)
    n.create_subscription(Odometry, '/%s/gt_odom' % r, lambda m, r=r: C[r].update(gt=m.pose.pose.position), 20)
    C[r]['pub'] = n.create_publisher(Twist, '/%s/cmd_vel' % r, 10)
n.create_subscription(Clock, '/clock', lambda m: C['clock'].append((time.time(), m.clock.sec + 1e-9 * m.clock.nanosec)), qos_profile_sensor_data)
def spin(sec, v=0.0):
    t = time.time()
    while time.time() - t < sec:
        tw = Twist(); tw.linear.x = v
        for r in rovers: C[r]['pub'].publish(tw)
        rclpy.spin_once(n, timeout_sec=0.05)
spin(4)
p0 = {r: C[r]['gt'] for r in rovers}; c0 = {r: (C[r]['lid'], C[r]['imu']) for r in rovers}; k0 = len(C['clock'])
spin(20, 0.3); spin(3)
ck = C['clock'][k0:]
sim = ck[-1][1] - ck[0][1] if len(ck) > 1 else float('nan'); wall = ck[-1][0] - ck[0][0] if len(ck) > 1 else float('nan')
print('sim %.1f s in %.1f s wall (real-time factor %.2f)' % (sim, wall, sim / wall if wall else float('nan')))
for r in rovers:
    a, b = p0[r], C[r]['gt']
    mv = math.hypot(b.x - a.x, b.y - a.y) if a and b else float('nan')
    print('%s: lidar %.1f Hz sim (%d x %d), imu %.1f Hz sim, gt moved %.2f m at 0.3 m/s' % (
        r, (C[r]['lid'] - c0[r][0]) / sim, C[r]['h'], C[r]['w'], (C[r]['imu'] - c0[r][1]) / sim, mv))
