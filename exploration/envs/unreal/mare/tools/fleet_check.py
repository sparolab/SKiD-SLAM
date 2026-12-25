import time, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2, Imu
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); n = Node('fleet_check')
R = {'': {}, '/rover2': {}}
for ns, d in R.items():
    d.update(odom=None, lid=0, imu=0)
    n.create_subscription(Odometry, ns + '/odom', lambda m, d=d: d.__setitem__('odom', m.pose.pose.position), 20)
    n.create_subscription(PointCloud2, ns + '/lidar/points', lambda m, d=d: d.__setitem__('lid', d['lid'] + 1), qos_profile_sensor_data)
    n.create_subscription(Imu, ns + '/imu/data', lambda m, d=d: d.__setitem__('imu', d['imu'] + 1), 20)
    d['pub'] = n.create_publisher(Twist, ns + '/cmd_vel', 10)
def spin(sec, cmds):
    t = time.time()
    while time.time() - t < sec:
        for ns, c in cmds.items(): R[ns]['pub'].publish(c)
        rclpy.spin_once(n, timeout_sec=0.05)
spin(3, {})
p0 = {ns: R[ns]['odom'] for ns in R}; c0 = {ns: (R[ns]['lid'], R[ns]['imu']) for ns in R}
fwd = Twist(); fwd.linear.x = 0.2; turn = Twist(); turn.angular.z = 0.3
spin(15, {'': fwd, '/rover2': turn})          # rover 1 forward, rover 2 turns in place
spin(4, {'': Twist(), '/rover2': Twist()})
for ns in R:
    a, b = p0[ns], R[ns]['odom']
    print('%-8s odom start (%.2f %.2f) end (%.2f %.2f) moved %.2f m | lidar %.1f Hz imu %.1f Hz' % (
        ns or 'rover1', a.x, a.y, b.x, b.y, ((b.x - a.x) ** 2 + (b.y - a.y) ** 2) ** .5,
        (R[ns]['lid'] - c0[ns][0]) / 19, (R[ns]['imu'] - c0[ns][1]) / 19))
