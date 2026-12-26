#!/usr/bin/env python3
"""ROS 2 (Jazzy): GSAT traversability as CUTE-Planner's travel map (replaces terrain_travel/heuristic_travel).

Inputs (stack namespace): gsat/points (nodes/gsat_cloud.py, Body_Chassis), odom (adapter, world <- Body_Chassis),
base_topic (CUTE's local height map, or heuristic_travel's travel map as the fallback for cells GSAT has not seen). Every `period` s the latest scan goes through
GSAT's preprocessing (drop points within filter_range m, level with the rover's roll/pitch) and the trained model
(../../../thirdparty/GSAT_Traversability, checkpoint `checkpoint`), which gives an anomaly distance per 0.15 m BEV cell
around the rover. travel_map is the height map with its `traversability` layer replaced by
    cost = cost_at_radius * distance / radius      (radius: GSAT's traversable radius from the checkpoint)
so a cell at GSAT's boundary costs cost_at_radius (CUTE's cute_sample_max_cost is 0.4); cells with fewer than
min_points LiDAR points (unseen, or the sparse far rings, which GSAT reads as anomalies) keep NaN.
With input tangent / tangent_slope (models trained on sharp/fleet/nodes/ground_tangent.py's representation), the scan is
first expressed relative to a smooth fitted ground surface: z becomes the offset along the surface normal (and,
for tangent_slope, the surface slope is a 4th point feature). GSAT learns rocks well but not steep ground (the
rover drove on slopes in its training data), so slope_limit_deg > 0 additionally costs slope_cost wherever the
fitted surface is steeper than that. CPU inference (PyTorch); without GSAT's compiled voxel op, nodes/gsat_voxel_torch.py stands in.
"""
import os
import sys
import types

import numpy as np
import rclpy
import torch
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32MultiArray

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, '..', '..', '..', '..', 'thirdparty')))   # the root thirdparty/: GSAT_Traversability.gsat...
try:
    import GSAT_Traversability.gsat.ops.voxel_op  # noqa: F401  (compiled CUDA op)
except ImportError:
    sys.path.insert(0, HERE)
    import gsat_voxel_torch
    sys.modules['GSAT_Traversability.gsat.ops.voxel_op'] = types.SimpleNamespace(hard_voxelize=gsat_voxel_torch.hard_voxelize)
    sys.modules['ops.voxel_op'] = sys.modules['GSAT_Traversability.gsat.ops.voxel_op']
sys.path.insert(0, os.path.normpath(os.path.join(HERE, '..', '..', '..', '..', 'thirdparty', 'GSAT_Traversability', 'gsat')))
from model import geo_feature, gsat_head  # noqa: E402
sys.path.insert(0, os.path.normpath(os.path.join(HERE, '..', '..', '..', '..', 'sharp', 'fleet', 'nodes')))
from ground_tangent import fit_surface, surface_slope, to_tangent  # noqa: E402


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def roll_pitch_yaw(R):
    return (np.arctan2(R[2, 1], R[2, 2]), np.arcsin(-np.clip(R[2, 0], -1, 1)), np.arctan2(R[1, 0], R[0, 0]))


class GsatTravel(Node):
    def __init__(self):
        super().__init__('gsat_travel')
        gp = lambda n, d: self.declare_parameter(n, d).value
        self.ckpt = gp('checkpoint', '')
        self.range = list(gp('point_range', [-12.0, -12.0, -2.0, 12.0, 12.0, 2.0]))
        self.vox = list(gp('voxel_size', [0.15, 0.15, 4.0]))
        self.filter_range = gp('filter_range', 2.5)
        self.cost_at_radius = gp('cost_at_radius', 0.4)
        self.period = gp('period', 1.0)
        self.near_fill = gp('near_fill', 0.0)
        self.input = gp('input', 'raw')               # raw | tangent | tangent_slope (as the checkpoint was trained)
        self.slope_limit = gp('slope_limit_deg', 0.0)  # > 0: fitted ground steeper than this costs slope_cost
        self.slope_cost = gp('slope_cost', 1.0)
        if self.input not in ('raw', 'tangent', 'tangent_slope'):
            raise RuntimeError(f'input must be raw, tangent or tangent_slope, not {self.input!r}')
        self.min_points = gp('min_points', 3)   # sparse far rings read as anomalies: such cells stay unknown
        # One scan fills only a few % of the height map's cells, so GSAT's costs are kept in a world grid (latest
        # value per cell) and the travel map is read from it.
        self.acc_half, self.acc_res = gp('memory_half_size', 200.0), None
        self.acc = None
        torch.set_num_threads(gp('threads', 4))
        if not os.path.isfile(self.ckpt):
            raise RuntimeError(f'GSAT checkpoint not found: {self.ckpt!r}')
        ck = torch.load(self.ckpt, map_location='cpu')
        extra = {'point_feature': True} if self.input == 'tangent_slope' else {}
        try:
            self.geo = geo_feature(voxel_size=self.vox, point_cloud_range=self.range, **extra)
        except TypeError as e:
            raise RuntimeError('input tangent_slope needs GSAT_Traversability with geo_feature(point_feature=...)') from e
        self.geo.load_state_dict(ck['feature_model']); self.geo.eval()
        self.head = gsat_head(); self.head.load_state_dict(ck['head_model']); self.head.eval()
        self.center = ck['center_c'].reshape(1, -1).float()
        r = ck.get('mean_radius_val')
        self.radius = float(r.item() if hasattr(r, 'item') else r)
        self.points, self.pose, self.map_msg = None, None, None
        self.create_subscription(PointCloud2, 'gsat/points', lambda m: setattr(self, 'points', m), qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', lambda m: setattr(self, 'pose', m), 10)
        # Base grid: CUTE's local height map, or a travel map (e.g. heuristic_travel's) whose traversability
        # layer then fills the cells GSAT has not seen.
        self.create_subscription(GridMap, gp('base_topic', 'height_mapping/local/map'),
                                 lambda m: setattr(self, 'map_msg', m), 1)
        self.pub = self.create_publisher(GridMap, 'travel_map', 1)
        self.create_timer(self.period, self.step)
        self.get_logger().info(f'GSAT travel map: {self.ckpt}, radius {self.radius:.3f}')

    @torch.no_grad()
    def gsat_bev(self, pts, R_body):
        """Anomaly distance and fitted ground slope (deg; NaN without a surface) per BEV cell (rows y, cols x) in the
        levelled body frame; NaN where there are no points."""
        roll, pitch, _ = roll_pitch_yaw(R_body)
        cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
        R_rp = np.array([[cp, sp * sr, sp * cr], [0, cr, -sr], [-sp, cp * sr, cp * cr]])   # Ry(pitch) Rx(roll)
        pts = pts[np.sum(pts[:, :2] ** 2, 1) > self.filter_range ** 2] @ R_rp.T
        x0, y0, z0, x1, y1, z1 = self.range
        pts = pts[(pts[:, 0] >= x0) & (pts[:, 0] <= x1) & (pts[:, 1] >= y0) & (pts[:, 1] <= y1)
                  & (pts[:, 2] >= z0) & (pts[:, 2] <= z1)]
        if len(pts) < 50:
            return None
        surf = fit_surface(pts) if (self.input != 'raw' or self.slope_limit > 0) else None
        if self.input == 'raw':
            inp = np.c_[pts, np.zeros(len(pts))].astype(np.float32)
        else:
            inp = to_tangent(pts, surf)
        inp = torch.from_numpy(inp)
        _, _, layer = self.geo([inp])
        latent, _, _, _ = self.head(layer)
        _, C, H, W = latent.shape
        dist = torch.sqrt(((latent.permute(0, 2, 3, 1).reshape(-1, C) - self.center) ** 2).sum(1) + 1e-6).view(H, W).numpy()
        count = np.zeros((H, W), int)
        gx = np.clip(((pts[:, 0] - x0) / self.vox[0]).astype(int), 0, W - 1)
        gy = np.clip(((pts[:, 1] - y0) / self.vox[1]).astype(int), 0, H - 1)
        np.add.at(count, (gy, gx), 1)
        dist[count < self.min_points] = np.nan
        slope = np.full((H, W), np.nan)
        if surf is not None and self.slope_limit > 0:
            iy, ix = np.where(count >= self.min_points)
            slope[iy, ix] = surface_slope(surf, x0 + (ix + 0.5) * self.vox[0], y0 + (iy + 0.5) * self.vox[1])
        return dist, slope

    def step(self):
        if self.points is None or self.pose is None or self.map_msg is None:
            return
        m = self.points
        pts = np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)[:, :3].astype(np.float64)
        p, q = self.pose.pose.pose.position, self.pose.pose.pose.orientation
        R = quat_to_R((q.x, q.y, q.z, q.w))
        bev = self.gsat_bev(pts[np.isfinite(pts).all(1)], R)
        if bev is None:
            return
        dist, slope = bev
        g = self.map_msg
        rows, cols = g.data[0].layout.dim[1].size, g.data[0].layout.dim[0].size   # dims: column_index, row_index
        res, cx, cy = g.info.resolution, g.info.pose.position.x, g.info.pose.position.y
        ur = (np.arange(rows) - g.outer_start_index) % rows   # circular buffer -> unwrapped index
        uc = (np.arange(cols) - g.inner_start_index) % cols
        wx = (cx + g.info.length_x / 2 - (ur + 0.5) * res)[:, None] * np.ones((1, cols))
        wy = (cy + g.info.length_y / 2 - (uc + 0.5) * res)[None, :] * np.ones((rows, 1))
        _, _, yaw = roll_pitch_yaw(R)
        dx, dy = wx - p.x, wy - p.y
        bx, by = np.cos(yaw) * dx + np.sin(yaw) * dy, -np.sin(yaw) * dx + np.cos(yaw) * dy   # levelled body frame
        x0, y0 = self.range[0], self.range[1]
        ix, iy = np.floor((bx - x0) / self.vox[0]).astype(int), np.floor((by - y0) / self.vox[1]).astype(int)
        H, W = dist.shape
        inside = (ix >= 0) & (ix < W) & (iy >= 0) & (iy < H)
        now = np.full((rows, cols), np.nan, np.float32)
        now[inside] = self.cost_at_radius * dist[iy[inside], ix[inside]] / self.radius
        steep = np.zeros_like(inside)
        steep[inside] = slope[iy[inside], ix[inside]] > self.slope_limit   # NaN compares False
        now[steep] = np.maximum(now[steep], self.slope_cost)
        if self.acc is None:
            self.acc_res = res
            n = int(2 * self.acc_half / res)
            self.acc = np.full((n, n), np.nan, np.float32)
        ax = np.floor((wx + self.acc_half) / self.acc_res).astype(int)
        ay = np.floor((wy + self.acc_half) / self.acc_res).astype(int)
        ok = (ax >= 0) & (ax < self.acc.shape[0]) & (ay >= 0) & (ay < self.acc.shape[1])
        fresh = ok & np.isfinite(now)
        self.acc[ax[fresh], ay[fresh]] = now[fresh]
        cost = np.full((rows, cols), np.nan, np.float32)
        if 'traversability' in g.layers:   # fallback where GSAT has no value
            base = g.data[g.layers.index('traversability')]
            cost = np.array(base.data, np.float32).reshape(cols, rows).T.copy()
        mem = np.full((rows, cols), np.nan, np.float32)
        mem[ok] = self.acc[ax[ok], ay[ok]]
        known = np.isfinite(mem)
        cost[known] = mem[known]
        # GSAT never sees within filter_range (its training drops the near field, where the rover body is);
        # such cells without a value from an earlier scan get near_fill instead of the heuristic's.
        near = (np.hypot(dx, dy) < self.filter_range) & ~known
        cost[near] = self.near_fill
        out = GridMap()
        out.header, out.info = g.header, g.info
        out.basic_layers, out.outer_start_index, out.inner_start_index = g.basic_layers, g.outer_start_index, g.inner_start_index
        out.layers, out.data = [], []
        for name, arr in zip(g.layers, g.data):
            if name in ('traversability',):
                continue
            out.layers.append(name); out.data.append(arr)
        layer = Float32MultiArray(); layer.layout = g.data[0].layout
        layer.data = cost.T.reshape(-1).tolist()   # column-major: data[col * rows + row]
        out.layers.append('traversability'); out.data.append(layer)
        self.pub.publish(out)


if __name__ == '__main__':
    rclpy.init()
    rclpy.spin(GsatTravel())
