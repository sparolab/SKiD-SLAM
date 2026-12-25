#!/usr/bin/env python3
"""GBPlanner's start box check on a map saved by stall_record.py:  python3 tools/stall_show.py FILE.npz ROBOT
The planner checks the voxels of an axis-aligned box (RobotParams size, plus size_extension by bound mode) around the
robot, max_ground_height above the elevation map; a voxel is occupied at a distance of at most one voxel. An occupied
voxel in this box rejects every edge from the robot. Prints the state per bound mode and the occupied voxels."""
import os
import sys

import numpy as np
import yaml

ENV = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))
sys.path.insert(0, os.path.join(ENV, '..', '..', '..', 'sharp', 'fleet'))
from config import Robot  # noqa: E402

d = np.load(sys.argv[1])
with open(Robot(ENV, sys.argv[2]).file('cute_ros2/gbplanner_config.yaml')) as f:
    cfg = yaml.safe_load(f)['/**/gbplanner_node']['ros__parameters']
R, height, V = cfg['RobotParams'], cfg['PlanningParams']['max_ground_height'], float(d['voxel_size'])
x, y, z, yaw = d['pose']
res, lx, ly, cx, cy = d['elevation_grid_info'][:5]
E = d['elevation_elevation']
ground = E[int((cx + lx / 2 - x) / res), int((cy + ly / 2 - y) / res)]
print(f'{d["reason"] if "reason" in d.files else ""}: robot ({x:.2f}, {y:.2f}, {z:.2f}), yaw {np.degrees(yaw):.0f} deg, ground truth {d["gt"].round(2).tolist()}; elevation map {ground:.2f}')
if 'path' in d.files and len(d['path']):
    A, t = d['path'][:, :2], d['track']
    seg = np.concatenate([a + np.linspace(0, 1, 50)[:, None] * (b - a) for a, b in zip(A[:-1], A[1:])] or [A])
    print(f'last path: {A.round(1).tolist()}; robot {np.linalg.norm(seg - [x, y], axis=1).min():.2f} m beside it, '
          f'{np.linalg.norm(A[-1] - [x, y]):.2f} m from its end; command v {t[-1, 4]:.2f} w {t[-1, 5]:.2f}')
vox = {tuple(i): (a, w) for i, a, w in zip(d['tsdf_index'].tolist(), d['tsdf_distance'], d['tsdf_weight'])}
c = np.floor(np.array([x, y, ground + height]) / V).astype(int)
size, lo, hi = (np.array(R[k], float) for k in ('size', 'size_extension_min', 'size_extension'))
for mode, s in (('extended', size + hi), ('relaxed', size + R['relax_ratio'] * lo + (1 - R['relax_ratio']) * hi), ('minimum', size + lo)):
    nb = np.floor(s / V + 0.5).astype(int)
    cells = [(a, b, e) for a in range(c[0] - nb[0] // 2, c[0] + -(-nb[0] // 2)) for b in range(c[1] - nb[1] // 2, c[1] + -(-nb[1] // 2))
             for e in range(c[2] - nb[2] // 2, c[2] + -(-nb[2] // 2))]
    occ = [(k, *vox[k]) for k in cells if k in vox and vox[k][0] <= V + 1e-6]
    print(f'{mode}: {len(cells)} voxels, {sum(k not in vox for k in cells)} unknown, {len(occ)} occupied')
cost = d['travel_traversability']
r = d['travel_grid_info']
cost = np.roll(cost, (-int(r[5]), -int(r[6])), (0, 1))
i, j, k = int((r[3] + r[1] / 2 - x) / r[0]), int((r[4] + r[2] / 2 - y) / r[0]), int(1.5 / r[0])
cost = cost[max(i - k, 0):i + k + 1, max(j - k, 0):j + k + 1]
print(f'travel cost within 1.5 m: max {np.nanmax(cost):.2f}, {np.mean(cost > cfg["PlanningParams"]["cute_sample_max_cost"]):.0%} above the sampling limit, {np.mean(np.isnan(cost)):.0%} unknown')
for k, a, w in occ:
    p = (np.array(k) + 0.5) * V
    print(f'   occupied: {(p[0] - x):+.2f} {(p[1] - y):+.2f} m from the robot, {p[2] - ground:.2f} m above the ground, distance {a:.2f}, weight {w:.3f}')
