#!/usr/bin/env python3
"""Switch, default off (launch argument drone_registration_full_view): the drone's map registration gets all 70 LiDAR rings instead of the upper 40.

Why: the keyframes' descriptor counts heights from the ground, and the drone finds the ground in its own scan. The upper 40 rings see
almost none, so the height is wrong in most keyframes. On the campus the registration uses the LiDAR that looks down.
What changes: only what the keyframe node and the intra-robot loops read (their input registered_scan is renamed to registration_scan in the
launch). Odometry, the planner's terrain and everything else keep their inputs.
In:  /<robot>/velodyne_points (70 rings, axes turned by pi about x, beam_status) and /<robot>/state_estimation (LiDAR pose in <robot>/map)
Out: /<robot>/registration_scan, the returns in <robot>/map, same stamp, x y z intensity"""
import collections

import numpy as np


def rotation(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def to_map(xyz, status, position, quaternion, nearest=0.8):
    """Returns (N, 3) in map axes: hits only, not nearer than the odometry's own limit"""
    p = xyz[status == 1].astype(float) * [1.0, -1.0, -1.0]                 # back to forward, left, up
    p = p[np.linalg.norm(p, axis=1) > nearest]
    return p @ rotation(*quaternion).T + position


def main():
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2, PointField
    rospy.init_node('registration_view')
    robot = rospy.get_param('~robot')
    pub = rospy.Publisher('/%s/registration_scan' % robot, PointCloud2, queue_size=5)
    scans, poses = collections.OrderedDict(), collections.OrderedDict()

    def send(stamp):
        if stamp not in scans or stamp not in poses:
            return
        c, o = scans.pop(stamp), poses.pop(stamp)
        at = {f.name: f.offset for f in c.fields}
        a = np.frombuffer(c.data, np.dtype(dict(names=['x', 'y', 'z', 's'], formats=['<f4', '<f4', '<f4', 'u1'], offsets=[at[k] for k in ('x', 'y', 'z', 'beam_status')],
                                               itemsize=c.point_step)), c.width * c.height)
        p, q = o.pose.pose.position, o.pose.pose.orientation
        w = to_map(np.stack([a['x'], a['y'], a['z']], 1), a['s'], [p.x, p.y, p.z], (q.x, q.y, q.z, q.w))
        m = PointCloud2()
        m.header.stamp, m.header.frame_id = c.header.stamp, o.header.frame_id
        out = np.zeros((len(w), 4), '<f4')
        out[:, :3] = w
        m.height, m.width, m.point_step, m.row_step, m.is_dense, m.data = 1, len(w), 16, 16 * len(w), True, out.tobytes()
        m.fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
        pub.publish(m)

    def keep(store, m):
        store[m.header.stamp.to_nsec()] = m
        while len(store) > 30:
            store.popitem(last=False)
        send(m.header.stamp.to_nsec())
    rospy.Subscriber('/%s/state_estimation' % robot, Odometry, lambda m: keep(poses, m), queue_size=30, tcp_nodelay=True)
    rospy.Subscriber('/%s/velodyne_points' % robot, PointCloud2, lambda m: keep(scans, m), queue_size=5, buff_size=1 << 24)
    rospy.spin()


if __name__ == '__main__':
    main()
