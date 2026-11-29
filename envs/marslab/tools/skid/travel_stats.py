#!/usr/bin/env python3
"""Summary of a CUTE travel map: python3 travel_stats.py /<ns>/travel_map [max_cost=0.4]"""
import sys, numpy as np, rclpy
from grid_map_msgs.msg import GridMap
from rclpy.utilities import remove_ros_args
argv = remove_ros_args(sys.argv); topic = argv[1]; mc = float(argv[2]) if len(argv) > 2 else 0.4
rclpy.init(); n = rclpy.create_node('travel_stats'); got = []
n.create_subscription(GridMap, topic, lambda m: got.append(m), 1)
while not got: rclpy.spin_once(n, timeout_sec=1.0)
g = got[0]
for name, arr in zip(g.layers, g.data):
    if name not in ('traversability', 'slope', 'roughness', 'step_height', 'elevation', 'confidence'):
        continue
    rows, cols = arr.layout.dim[1].size, arr.layout.dim[0].size
    a = np.array(arr.data, np.float32).reshape(cols, rows).T
    v = a[np.isfinite(a)]
    c = a[rows // 2 - 10:rows // 2 + 10, cols // 2 - 10:cols // 2 + 10]; cv = c[np.isfinite(c)]
    extra = f', <= {mc}: {np.mean(v <= mc):.2f} (centre 4 m: {np.mean(cv <= mc) if cv.size else float("nan"):.2f})' if name == 'traversability' else ''
    print(f'{name}: {v.size}/{a.size} valid, median {np.median(v) if v.size else float("nan"):.3f}, p90 {np.percentile(v, 90) if v.size else float("nan"):.3f}{extra}')
