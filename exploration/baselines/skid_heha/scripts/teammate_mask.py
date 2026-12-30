"""Teammate masking of heha_robot_bridge (SKID_HEHA_MASK_TEAMMATES); no ROS needed.

A robot's LiDAR sees its teammates. HEHA's map only accumulates (SharedMap::insert never clears a cell), so a
teammate seen once stays an obstacle column where it stood; when a robot later stands in or next to such a column,
HEHA finds no free cell to start from and plans nothing for it. The bridge therefore drops the scan points inside a
box around every teammate whose pose is known in the frame of the scan, at the scan's time.

The box of one teammate, in its heading frame (yaw only), around its body centre (sensor - sensor_offset_x ahead):
  x: +-(vehicle length / 2 + margin)      y: +-(vehicle width / 2 + margin)
  z: from its floor + clearance (sensor z - the floor distance HEHA uses for it) to its base + top_above_base
     (base = sensor z - sensor_above_base). A teammate HEHA does not plan (the drone) has no floor known: the box
     then starts below_base_unknown_floor under its base.
"""
import bisect
import math

import numpy as np


class Body:
    """Geometry of one teammate, from its navigation parameters (config/navigation/<platform>.yaml) and launch."""

    def __init__(self, length, width, sensor_offset_x=0.0, sensor_above_base=0.0, floor_below=None):
        self.length, self.width = float(length), float(width)
        self.sensor_offset_x = float(sensor_offset_x)
        self.sensor_above_base = float(sensor_above_base)
        self.floor_below = None if floor_below is None else float(floor_below)  # sensor z - floor z


class Box:
    """Yaw-rotated box: centre (x, y), heading yaw, half extents, z range."""

    def __init__(self, cx, cy, yaw, half_length, half_width, z_low, z_high):
        self.cx, self.cy, self.yaw = cx, cy, yaw
        self.half_length, self.half_width = half_length, half_width
        self.z_low, self.z_high = z_low, z_high

    def contains(self, points):
        """Boolean per row of points (N x 3)."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = points[:, 0] - self.cx, points[:, 1] - self.cy
        u, v = c * dx + s * dy, -s * dx + c * dy
        return ((np.abs(u) <= self.half_length) & (np.abs(v) <= self.half_width) &
                (points[:, 2] >= self.z_low) & (points[:, 2] <= self.z_high))


def box_of(sensor, yaw, body, margin=0.3, top_above_base=1.0, clearance=0.1, below_base_unknown_floor=0.5):
    """Box around a teammate whose LiDAR is at sensor (x, y, z) with heading yaw, in the frame of the points."""
    c, s = math.cos(yaw), math.sin(yaw)
    cx, cy = sensor[0] - c * body.sensor_offset_x, sensor[1] - s * body.sensor_offset_x
    base = sensor[2] - body.sensor_above_base
    if body.floor_below is not None:
        low = sensor[2] - body.floor_below + clearance
    else:
        low = base - below_base_unknown_floor
    return Box(cx, cy, yaw, body.length / 2 + margin, body.width / 2 + margin, low, base + top_above_base)


def keep_outside(points, boxes):
    """Boolean per row of points: True where the point lies in none of the boxes."""
    keep = np.ones(len(points), dtype=bool)
    for box in boxes:
        keep &= ~box.contains(points)
    return keep


class PoseHistory:
    """Sensor poses (x, y, z, yaw) of one teammate over time, one sample per min_dt; nearest-sample lookup."""

    def __init__(self, min_dt=0.1):
        self.min_dt = min_dt
        self.times, self.poses = [], []

    def add(self, t, xyz, yaw):
        """Called from one subscriber thread; nearest() may run at the same time in another."""
        pose = (np.asarray(xyz, dtype=float), float(yaw))
        if self.times and t < self.times[-1]:  # the clock went back (simulation reset): start again
            self.times, self.poses = [t], [pose]
            return
        if self.times and t - self.times[-1] < self.min_dt:
            return
        self.poses.append(pose)  # poses first: a reader never sees a time without its pose
        self.times.append(t)

    def nearest(self, t, max_dt):
        """(xyz, yaw) of the sample nearest to t, or None if there is none within max_dt."""
        times, poses = self.times, self.poses
        n = len(times)
        if not n:
            return None
        i = bisect.bisect_left(times, t, 0, n)
        best = min((j for j in (i - 1, i) if 0 <= j < n), key=lambda j: abs(times[j] - t))
        if abs(times[best] - t) > max_dt:
            return None
        return poses[best]


def in_frame(pose, R, t):
    """Sensor pose (xyz, yaw) of a teammate's own frame expressed in a frame given by R, t (frame <- teammate)."""
    xyz, yaw = pose
    return R @ xyz + t, yaw + math.atan2(R[1, 0], R[0, 0])
