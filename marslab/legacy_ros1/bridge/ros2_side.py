"""ROS 2 side of the MarsLab <-> ROS 1 relay (runs in Isaac Sim's Python).

Sends /clock, /rover/GT_Trajectory and /rover/lidar/points (throttled) to the ROS 1
side over a local TCP socket and publishes the velocity commands it gets back.
"""
import pickle, socket, struct, threading, time, sys
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import Twist

PORT = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1] else 47011
PC_HZ = 5.0

def tsec(t): return t.sec + 1e-9 * t.nanosec
def stamp(h): return tsec(h.stamp)

class Relay(Node):
    def __init__(self, sock):
        super().__init__('marslab_relay2')
        self.sock, self.lock, self.last_pc = sock, threading.Lock(), -1e9
        self.cmd = self.create_publisher(Twist, '/rover/cmd_vel', 10)
        self.create_subscription(Clock, '/clock', lambda m: self.send(('clock', tsec(m.clock))), 10)
        self.create_subscription(Odometry, '/rover/GT_Trajectory', self.on_gt, 10)
        self.create_subscription(PointCloud2, '/rover/lidar/points', self.on_pc, qos_profile_sensor_data)
        threading.Thread(target=self.rx, daemon=True).start()
    def send(self, obj):
        b = pickle.dumps(obj, protocol=2)
        with self.lock: self.sock.sendall(struct.pack('!I', len(b)) + b)
    def on_gt(self, m):
        p, q, v, w = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear, m.twist.twist.angular
        self.send(('gt', stamp(m.header), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w), (v.x, v.y, v.z), (w.x, w.y, w.z)))
    def on_pc(self, m):
        t = stamp(m.header)
        if t - self.last_pc < 1.0 / PC_HZ: return
        self.last_pc = t
        fields = [(f.name, f.offset, f.datatype, f.count) for f in m.fields]
        self.send(('pc', t, m.header.frame_id, m.height, m.width, m.point_step, m.row_step, m.is_dense, fields, bytes(m.data)))
    def rx(self):
        buf = b''
        while True:
            d = self.sock.recv(65536)
            if not d: return
            buf += d
            while len(buf) >= 4:
                n = struct.unpack('!I', buf[:4])[0]
                if len(buf) < 4 + n: break
                kind, vx, wz = pickle.loads(buf[4:4 + n]); buf = buf[4 + n:]
                t = Twist(); t.linear.x, t.angular.z = float(vx), float(wz); self.cmd.publish(t)

while True:
    try:
        s = socket.create_connection(('127.0.0.1', PORT)); break
    except OSError: time.sleep(1)
rclpy.init(); rclpy.spin(Relay(s))
