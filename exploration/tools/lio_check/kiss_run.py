#!/usr/bin/env python3
"""Offline KISS-ICP (pip kiss-icp==1.3.0) on one robot's raw cloud. LiDAR only; no GT, no IMU.

usage: kiss_run.py PREP_BAG ROBOT OUT_TUM   (PREP_BAG from prep.py: filtered, level LiDAR frame)
One parameter set per sensor type (PARAMS). The output pose is the level LiDAR reference frame's, starting at identity.
No de-skew: both Gazebo LiDAR plugins capture a whole scan at one simulated instant.
Writes OUT_TUM (t x y z qx qy qz qw) and OUT_TUM.cpu.json (process CPU seconds per scan).
"""
import json, os, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lio_common import SENSOR
from cloud_io import read_xyz
from kiss_icp.config import KISSConfig
from kiss_icp.kiss_icp import KissICP

PARAMS = {  # per sensor type, never per run
    "os1": dict(min_range=1.0, max_range=100.0),
    "avia": dict(min_range=0.5, max_range=100.0),
    "mid360": dict(min_range=0.8, max_range=100.0),
}


def rot_to_quat(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2
    y = np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2
    z = np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2
    x = np.copysign(x, R[2, 1] - R[1, 2]); y = np.copysign(y, R[0, 2] - R[2, 0]); z = np.copysign(z, R[1, 0] - R[0, 1])
    return x, y, z, w


def main():
    bag, robot, out = sys.argv[1:4]
    sensor = SENSOR[robot]
    cfg = KISSConfig()
    cfg.data.deskew = False
    cfg.data.min_range = PARAMS[sensor]["min_range"]; cfg.data.max_range = PARAMS[sensor]["max_range"]
    cfg.mapping.voxel_size = cfg.data.max_range / 100.0
    cfg.registration.max_num_threads = 1
    odo = KissICP(cfg)
    cpu = []
    with open(out, "w") as f:
        for stamp, pts in read_xyz(bag, "/points"):
            c0 = time.process_time()
            odo.register_frame(pts.astype(np.float64), np.zeros(len(pts)))
            cpu.append(time.process_time() - c0)
            T = odo.last_pose
            f.write("%.6f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n" % ((stamp,) + tuple(T[:3, 3]) + rot_to_quat(T[:3, :3])))
    json.dump({"scans": len(cpu), "cpu_s_mean": float(np.mean(cpu)), "cpu_s_p95": float(np.percentile(cpu, 95)),
               "cpu_s_max": float(np.max(cpu)), "params": PARAMS[sensor]}, open(out + ".cpu.json", "w"), indent=1)


if __name__ == "__main__":
    main()
