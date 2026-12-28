#!/usr/bin/env python3
"""Diagnosis option for Point-LIO: it publishes only its 0.5 m downsampled scan in the world frame,
while FAST-LIO (dense_publish_en) publishes the full scan. Rebuild the full world-frame scan from the
gated sensor-frame cloud and Point-LIO's odometry at the same stamp (identity LiDAR-IMU extrinsic)."""
import numpy as np, rospy
from sensor_msgs.msg import PointCloud2, PointField
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation as Rot
rospy.init_node("plio_dense_cloud")
pub = rospy.Publisher(rospy.get_param("~output_topic"), PointCloud2, queue_size=5)
clouds, odoms = {}, {}
F = [PointField("x",0,7,1),PointField("y",4,7,1),PointField("z",8,7,1),PointField("intensity",12,7,1)]
def key(stamp): return int(round(stamp.to_sec() * 1000))
def emit(k):
    m, o = clouds.pop(k), odoms.pop(k)
    off = {f.name: f.offset for f in m.fields}
    dt = np.dtype({"names":["x","y","z","i"],"formats":["<f4"]*4,"offsets":[off["x"],off["y"],off["z"],off["intensity"]],"itemsize":m.point_step})
    a = np.frombuffer(m.data, dtype=dt, count=m.width*m.height)
    P = np.stack([a["x"], a["y"], a["z"]], 1).astype(np.float64); ok = np.isfinite(P).all(1); P, I = P[ok], a["i"][ok]
    p, q = o.pose.pose.position, o.pose.pose.orientation
    W = Rot.from_quat([q.x, q.y, q.z, q.w]).apply(P) + [p.x, p.y, p.z]
    out = np.zeros(len(W), dtype=np.dtype({"names":["x","y","z","i"],"formats":["<f4"]*4,"offsets":[0,4,8,12],"itemsize":16}))
    out["x"], out["y"], out["z"], out["i"] = W[:,0], W[:,1], W[:,2], I
    r = PointCloud2(height=1, width=len(out), fields=F, is_bigendian=False, point_step=16, row_step=16*len(out), is_dense=True)
    r.header.stamp = o.header.stamp; r.header.frame_id = o.header.frame_id; r.data = out.tobytes(); pub.publish(r)
def prune(d):
    for k in sorted(d)[:-20]: d.pop(k, None)
def on_cloud(m):
    k = key(m.header.stamp); clouds[k] = m
    for kk in (k, k+1, k-1):
        if kk in odoms: odoms[k] = odoms.pop(kk); emit(k); return
    prune(clouds)
def on_odom(o):
    k = key(o.header.stamp)
    for kk in (k, k+1, k-1):
        if kk in clouds: odoms[kk] = o; emit(kk); return
    odoms[k] = o; prune(odoms)
rospy.Subscriber(rospy.get_param("~cloud_topic"), PointCloud2, on_cloud, queue_size=5)
rospy.Subscriber(rospy.get_param("~odometry_topic"), Odometry, on_odom, queue_size=20)
rospy.spin()
