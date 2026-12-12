# odom2npz.py BAG OUT.npz: every nav_msgs/Odometry topic in BAG -> OUT.npz {topic_name: (t, x, y, z, qx, qy, qz, qw)}
import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
rd = rosbag2_py.SequentialReader()
rd.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
types = {t.name: t.type for t in rd.get_all_topics_and_types()}
want = [k for k, v in types.items() if v == 'nav_msgs/msg/Odometry']
rd.set_filter(rosbag2_py.StorageFilter(topics=want)); out = {k: [] for k in want}
while rd.has_next():
    tp, data, _ = rd.read_next(); m = deserialize_message(data, Odometry)
    p, q = m.pose.pose.position, m.pose.pose.orientation
    out[tp].append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
np.savez(sys.argv[2], **{k.strip('/').replace('/', '__'): np.array(v) for k, v in out.items()})
print({k: len(v) for k, v in out.items()}, '| frames:', set())
