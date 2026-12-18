#!/usr/bin/env python3
"""Smoke input for skid_intra: one robot's keyframe dump (<run>/keyframes/<robot>.kfdump) as the topics the node reads,
/<robot>/registered_scan (the keyframe's points in the odometry frame) then the adapter's descriptor
/<robot>/commerge_transport/adapter/descriptors_out (pose, stamp, InLiER tokens), keyframe by keyframe.

usage: kfdump_publish.py <kfdump> <robot> [rate_hz=20] [max_keyframes=0]
"""
import struct
import sys

import numpy as np
import rospy
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointField
from skid_msgs.msg import CommergeDescriptor
from std_msgs.msg import Header
from geometry_msgs.msg import Pose


def records(path):
    with open(path, "rb") as f:
        b = f.read()
    at = 0
    while at + 4 <= len(b):
        try:
            magic, kid, stamp, epoch = struct.unpack_from("<IQdQ", b, at)
            at += 28
            T = np.array(struct.unpack_from("<16d", b, at)).reshape(4, 4)
            at += 128 + 128
            (K,) = struct.unpack_from("<I", b, at)
            at += 4
            tokens = list(struct.unpack_from("<%dQ" % K, b, at))
            at += 8 * K + 24 * K
            (N,) = struct.unpack_from("<I", b, at)
            at += 4
            pts = np.frombuffer(b, dtype="<f4", count=3 * N, offset=at).reshape(N, 3)
            at += 12 * N
        except struct.error:
            return
        yield kid, stamp, T, tokens, pts


def quat(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


def main():
    path, robot = sys.argv[1], sys.argv[2]
    rate = float(sys.argv[3]) if len(sys.argv) > 3 else 20.0
    limit = int(sys.argv[4]) if len(sys.argv) > 4 else 0
    rospy.init_node("kfdump_publish", anonymous=True)
    pc = rospy.Publisher("/%s/registered_scan" % robot, point_cloud2.PointCloud2, queue_size=50)
    dp = rospy.Publisher("/%s/commerge_transport/adapter/descriptors_out" % robot, CommergeDescriptor, queue_size=50)
    rospy.sleep(1.0)
    fields = [PointField("x", 0, 7, 1), PointField("y", 4, 7, 1), PointField("z", 8, 7, 1)]
    r = rospy.Rate(rate)
    n = 0
    for kid, stamp, T, tokens, pts in records(path):
        if rospy.is_shutdown() or (limit and n >= limit):
            break
        h = Header(stamp=rospy.Time.from_sec(stamp), frame_id=robot + "/map")
        w = (pts.astype(np.float64) @ T[:3, :3].T + T[:3, 3]).astype(np.float32)
        pc.publish(point_cloud2.create_cloud(h, fields, w.tolist()))
        rospy.sleep(0.005)
        d = CommergeDescriptor()
        d.header = h
        d.robot_id = robot
        d.keyframe_id = kid
        d.source_stamp = h.stamp
        p = Pose()
        p.position.x, p.position.y, p.position.z = T[:3, 3]
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = quat(T[:3, :3])
        d.local_sensor_pose = p
        d.descriptor_backend = "inlier"
        d.inlier_tokens = tokens
        dp.publish(d)
        n += 1
        r.sleep()
    print("published", n, "keyframes")


if __name__ == "__main__":
    main()
