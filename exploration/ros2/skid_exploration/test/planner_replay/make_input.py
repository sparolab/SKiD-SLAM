#!/usr/bin/env python3
"""The planner's recorded input: the poses that go with the scans of ../replay/make_input.py (ROS 1 rosbag; run it once).

  make_input.py <robot2_sensors.bag> <input dir of ../replay/make_input.py> [--robot robot2]
Adds to that folder, from the bag's own TF (the estimated map frame of the run, not the simulator's pose):
  body.npy    stamp ns, xyz, quaternion xyzw of <robot>/map -> <robot>/base_link for every scan that has one
  sensor.npy  xyz, quaternion of <robot>/base_link -> <robot>/velodyne (static)
A scan without a transform at its own stamp gets none (the run's bridge sends the pose at the scan's stamp too).
"""
import argparse
import os

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation


def chain(static, parent, child):
    """The static transform parent -> child, through the intermediate frames."""
    p, q, at = np.zeros(3), Rotation.from_quat([0, 0, 0, 1]), child
    while at != parent:
        up, tp, tq = static[at]
        p, q, at = tp + tq.apply(p), tq * q, up
    return p, q


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('input')
    ap.add_argument('--robot', default='robot2')
    a = ap.parse_args()
    static, moving = {}, {}
    with rosbag.Bag(a.bag) as bag:
        for topic, m, _ in bag.read_messages(topics=['/tf', '/tf_static']):
            for t in m.transforms:
                v, r = t.transform.translation, t.transform.rotation
                p, q = np.array([v.x, v.y, v.z]), Rotation.from_quat([r.x, r.y, r.z, r.w])
                if topic == '/tf_static':
                    static[t.child_frame_id] = (t.header.frame_id, p, q)
                elif t.header.frame_id == a.robot + '/map':
                    moving.setdefault(t.child_frame_id, {})[t.header.stamp.to_nsec()] = (p, q)
    (base, poses), = moving.items()
    tb, rb = chain(static, base, a.robot + '/base_link')
    rows = []
    for stamp in np.load(os.path.join(a.input, 'scans.npy'))[:, 0]:
        if int(stamp) in poses:
            p, q = poses[int(stamp)]
            rows.append(np.r_[float(stamp), p + q.apply(tb), (q * rb).as_quat()])
    np.save(os.path.join(a.input, 'body.npy'), np.array(rows))
    p, q = chain(static, a.robot + '/base_link', a.robot + '/velodyne')
    np.save(os.path.join(a.input, 'sensor.npy'), np.r_[p, q.as_quat()])
    print('%d scans with a pose; %s/map -> %s; sensor at %s' % (len(rows), a.robot, base, np.round(p, 3)))


if __name__ == '__main__':
    main()
