"""Shared loading for the offline LIO check (GT, IMU, mounts). GT is used for evaluation only.

GT sources (both in the bag recorded by record_lio.sh):
  robot1 (Scout), robot2 (ANYmal C): /gazebo/model_states, model pose = Gazebo model base; stamp = sim receipt time.
  robot3 (drone, aerial mode): /robot3/aerial/ground_truth/body_odometry (p3d on drone_body, stamped, world twist).
The LiDAR/IMU reference frame robotN/velodyne sits at MOUNT[robot] in the GT body frame with identity rotation
(robot.launch sensor_offset_x / model_sensor_z; lio_imu.urdf.xacro co-locates the IMU with it).
"""
import numpy as np
import rosbag

MOUNT = {"robot1": np.array([0.0, 0.0, 0.4877]),
         "robot2": np.array([0.25, 0.0, 0.45]),
         "robot3": np.array([0.0, 0.0, -0.20])}
SENSOR = {"robot1": "os1", "robot2": "avia", "robot3": "mid360"}
P3D = {"robot3": "/robot3/aerial/ground_truth/body_odometry"}


def read_messages(bag_paths, topics):
    """Messages of a bag or of split parts, in order. bag_paths: path, comma-separated paths, or list."""
    if isinstance(bag_paths, str):
        bag_paths = bag_paths.split(",")
    for path in bag_paths:
        with rosbag.Bag(path) as b:
            for item in b.read_messages(topics=topics):
                yield item


def quat_to_R(q):
    """q = (x, y, z, w), array (...,4) -> (...,3,3)."""
    q = np.asarray(q, float)
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    x, y, z, w = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    R = np.empty(q.shape[:-1] + (3, 3))
    R[..., 0, 0] = 1 - 2 * (y * y + z * z); R[..., 0, 1] = 2 * (x * y - z * w); R[..., 0, 2] = 2 * (x * z + y * w)
    R[..., 1, 0] = 2 * (x * y + z * w); R[..., 1, 1] = 1 - 2 * (x * x + z * z); R[..., 1, 2] = 2 * (y * z - x * w)
    R[..., 2, 0] = 2 * (x * z - y * w); R[..., 2, 1] = 2 * (y * z + x * w); R[..., 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def log_so3(R):
    c = np.clip((np.trace(R, axis1=-2, axis2=-1) - 1) / 2, -1, 1)
    th = np.arccos(c)
    v = np.stack([R[..., 2, 1] - R[..., 1, 2], R[..., 0, 2] - R[..., 2, 0], R[..., 1, 0] - R[..., 0, 1]], -1)
    s = np.where(th < 1e-9, 2.0, 2 * np.sin(np.maximum(th, 1e-12)) / np.maximum(th, 1e-12))
    return v / s[..., None]


def load_gt(bag_path, robot, source=None):
    """Returns dict t, p (body origin, world), R (world<-body), v, w (world axes)."""
    topic = source or P3D.get(robot, "/gazebo/model_states")
    T, P, Q, V, W = [], [], [], [], []
    if True:
        for _, m, t in read_messages(bag_path, [topic]):
            if topic.endswith("model_states"):
                if robot not in m.name:
                    continue
                i = m.name.index(robot); pose, tw = m.pose[i], m.twist[i]; ts = t.to_sec()
            else:
                pose, tw = m.pose.pose, m.twist.twist; ts = m.header.stamp.to_sec()
            T.append(ts)
            P.append([pose.position.x, pose.position.y, pose.position.z])
            Q.append([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])
            V.append([tw.linear.x, tw.linear.y, tw.linear.z]); W.append([tw.angular.x, tw.angular.y, tw.angular.z])
    if not T and source is None and topic != "/gazebo/model_states":
        return load_gt(bag_path, robot, "/gazebo/model_states")  # p3d off (non-GT backend): model pose
    T = np.array(T); o = np.argsort(T, kind="stable")
    T = T[o]
    keep = np.concatenate([np.diff(T) > 0, [True]])  # one GT sample per receipt stamp (the latest)
    sel = o[keep]
    return {"t": T[keep], "p": np.array(P)[sel], "R": quat_to_R(np.array(Q)[sel]),
            "v": np.array(V)[sel], "w": np.array(W)[sel]}


def gt_lidar(gt, robot):
    """GT pose of the LiDAR/IMU reference frame: (t, p_L, R_WL)."""
    return gt["t"], gt["p"] + np.einsum("nij,j->ni", gt["R"], MOUNT[robot]), gt["R"]


def load_imu(bag_path, robot, topic=None):
    topic = topic or "/%s/imu/data" % robot
    T, A, G = [], [], []
    if True:
        for _, m, _ in read_messages(bag_path, [topic]):
            T.append(m.header.stamp.to_sec())
            A.append([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
            G.append([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])
    return np.array(T), np.array(A), np.array(G)


def interp_pose(t_src, p, R, t_q):
    """Linear position / SO(3) slerp interpolation; returns mask of valid queries."""
    ok = (t_q >= t_src[0]) & (t_q <= t_src[-1])
    tq = t_q[ok]
    j = np.clip(np.searchsorted(t_src, tq) - 1, 0, len(t_src) - 2)
    a = ((tq - t_src[j]) / np.maximum(t_src[j + 1] - t_src[j], 1e-12))[:, None]
    pq = p[j] * (1 - a) + p[j + 1] * a
    dR = np.einsum("nji,njk->nik", R[j], R[j + 1])
    Rq = np.einsum("nij,njk->nik", R[j], exp_so3(log_so3(dR) * a))
    return ok, pq, Rq


def exp_so3(v):
    th = np.linalg.norm(v, axis=-1)
    k = v / np.maximum(th, 1e-12)[..., None]
    K = np.zeros(v.shape[:-1] + (3, 3))
    K[..., 0, 1] = -k[..., 2]; K[..., 0, 2] = k[..., 1]; K[..., 1, 0] = k[..., 2]
    K[..., 1, 2] = -k[..., 0]; K[..., 2, 0] = -k[..., 1]; K[..., 2, 1] = k[..., 0]
    s, c = np.sin(th)[..., None, None], np.cos(th)[..., None, None]
    return np.eye(3) + s * K + (1 - c) * K @ K


def yaw_of(R):
    return np.arctan2(R[..., 1, 0], R[..., 0, 0])
