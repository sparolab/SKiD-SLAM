#!/usr/bin/env python3
"""ROS 1 side of the MarsLab relay: republishes clock, GT odometry, TF and LiDAR,
and forwards /cmd_vel back to MarsLab."""
import pickle, socket, struct, threading
import numpy as np
import rospy, tf2_ros
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import Twist, TransformStamped

rospy.init_node('marslab_relay1')
port = rospy.get_param('~port', 47011)
world, body = rospy.get_param('~world_frame', 'world'), rospy.get_param('~body_frame', 'Body_Chassis')
pub_clock = rospy.Publisher('/clock', Clock, queue_size=10)
pub_odom = rospy.Publisher('/gt_odom', Odometry, queue_size=10)
pub_pc = rospy.Publisher('/input_pointcloud', PointCloud2, queue_size=2)
# Points on the rover itself, as a box in the lidar frame (lidar sits 0.45/0.25/2.2 m from Body_Chassis).
SELF_LO, SELF_HI = np.array(rospy.get_param('~self_box_lo', [-2.2, -1.8, -2.4])), np.array(rospy.get_param('~self_box_hi', [1.4, 1.3, 0.6]))
tfb, stb = tf2_ros.TransformBroadcaster(), tf2_ros.StaticTransformBroadcaster()
st = TransformStamped(); st.header.frame_id, st.child_frame_id = body, 'lidar_link'
st.transform.translation.x, st.transform.translation.y, st.transform.translation.z = rospy.get_param('~lidar_xyz', [0.45, 0.25, 2.2])
st.transform.rotation.w = 1.0; stb.sendTransform(st)

srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(('127.0.0.1', port)); srv.listen(1)
rospy.loginfo('waiting for MarsLab relay on %d', port)
conn, _ = srv.accept(); lock = threading.Lock()
conn.settimeout(None)   # rospy sets a default socket timeout; MarsLab may be silent for a while
def on_cmd(m):
    b = pickle.dumps(('cmd', m.linear.x, m.angular.z), protocol=2)
    with lock: conn.sendall(struct.pack('!I', len(b)) + b)
rospy.Subscriber('/cmd_vel', Twist, on_cmd, queue_size=1)
def T(t): return rospy.Time.from_sec(t)
# World origin = rover start position, so planner bounds and samples are relative to the start.
origin = None
buf = b''
while not rospy.is_shutdown():
    d = conn.recv(1 << 20)
    if not d: break
    buf += d
    while len(buf) >= 4:
        n = struct.unpack('!I', buf[:4])[0]
        if len(buf) < 4 + n: break
        msg = pickle.loads(buf[4:4 + n], encoding='bytes'); buf = buf[4 + n:]
        kind = msg[0].decode() if isinstance(msg[0], bytes) else msg[0]
        if kind == 'clock':
            c = Clock(); c.clock = T(msg[1]); pub_clock.publish(c)
        elif kind == 'gt':
            _, t, p, q, v, w = msg
            if origin is None: origin = p; rospy.loginfo('world origin at MarsLab map %s', p)
            p = (p[0] - origin[0], p[1] - origin[1], p[2] - origin[2])
            o = Odometry(); o.header.stamp, o.header.frame_id, o.child_frame_id = T(t), world, body
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = p
            o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
            o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = v
            o.twist.twist.angular.x, o.twist.twist.angular.y, o.twist.twist.angular.z = w
            pub_odom.publish(o)
            tr = TransformStamped(); tr.header, tr.child_frame_id = o.header, body
            tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = p
            tr.transform.rotation = o.pose.pose.orientation; tfb.sendTransform(tr)
        elif kind == 'pc':
            _, t, frame, h, wd, ps, rs, dense, fields, data = msg
            m = PointCloud2(); m.header.stamp = T(t); m.header.frame_id = frame.decode() if isinstance(frame, bytes) else frame
            m.height, m.width, m.point_step, m.row_step, m.is_dense, m.is_bigendian = h, wd, ps, rs, dense, False
            m.fields = [PointField(name=(f[0].decode() if isinstance(f[0], bytes) else f[0]), offset=f[1], datatype=f[2], count=f[3]) for f in fields]
            if ps == 12 and h == 1:
                a = np.frombuffer(data, np.float32).reshape(-1, 3)
                keep = ~np.all((a > SELF_LO) & (a < SELF_HI), axis=1)
                a = a[keep]; m.width = len(a); m.row_step = 12 * len(a); data = a.tobytes()
            m.data = data; pub_pc.publish(m)
