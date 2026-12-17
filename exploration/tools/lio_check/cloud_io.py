"""PointCloud2 reading/writing for the offline LIO check, and the closed-loop input filter replicated offline.

The filter is fastlio_cloud_filter's (robot.launch): drop rays with beam_status != 1 when the field exists, drop
non-finite points and points inside the self-filter radius, rotate the MID-360 optical frame by the mount roll.
Output = PointXYZI in the level LiDAR/IMU reference frame robotN/velodyne.
"""
import numpy as np
import rosbag
from sensor_msgs.msg import PointCloud2, PointField

# Fixed mount rotation raw cloud frame -> level LiDAR/IMU reference (URDF / robot.launch, not GT).
EXTRINSIC_R = {"os1": np.eye(3), "avia": np.eye(3), "mid360": np.diag([1.0, -1.0, -1.0])}  # mid360: Rx(pi)
# robot.launch self_filter_radius_m for this fleet: Scout/OS1 0, ANYmal/Avia 0.1, drone/MID-360 0.8
SELF_RADIUS = {"robot1": 0.0, "robot2": 0.1, "robot3": 0.8}


def _field(buf, off, name, dtype):
    o = off[name]
    w = np.dtype(dtype).itemsize
    return buf[:, o:o + w].copy().view(dtype)[:, 0]


def cloud_xyzi(m):
    off = {f.name: f.offset for f in m.fields}
    n = m.width * m.height
    buf = np.frombuffer(m.data, dtype=np.uint8).reshape(n, m.point_step)
    pts = np.stack([_field(buf, off, k, np.float32) for k in ("x", "y", "z")], 1)
    inten = _field(buf, off, "intensity", np.float32) if "intensity" in off else np.zeros(n, np.float32)
    keep = np.all(np.isfinite(pts), 1) & np.isfinite(inten)
    if "beam_status" in off:
        keep &= _field(buf, off, "beam_status", np.uint8) == 1
    return pts[keep], inten[keep]


def filtered(m, robot, sensor):
    pts, inten = cloud_xyzi(m)
    r = SELF_RADIUS[robot]
    k = np.einsum("ij,ij->i", pts, pts) >= r * r
    return pts[k] @ EXTRINSIC_R[sensor].T, inten[k]


def make_cloud(stamp, frame, pts, inten):
    m = PointCloud2()
    m.header.stamp = stamp; m.header.frame_id = frame
    m.height = 1; m.width = len(pts)
    m.fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate(("x", "y", "z", "intensity"))]
    m.is_bigendian = False; m.point_step = 16; m.row_step = 16 * len(pts); m.is_dense = True
    m.data = np.hstack([pts.astype(np.float32), inten.astype(np.float32)[:, None]]).tobytes()
    return m


def read_xyz(bag_path, topic):
    """(stamp, Nx3) from an already prepared bag."""
    with rosbag.Bag(bag_path) as b:
        for _, m, _ in b.read_messages(topics=[topic]):
            pts, _ = cloud_xyzi(m)
            yield m.header.stamp.to_sec(), pts
