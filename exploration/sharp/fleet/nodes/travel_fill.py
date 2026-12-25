#!/usr/bin/env python3
"""ROS 2 (Jazzy): fill the travel map under the rover before CUTE-Planner reads it.

The LiDAR (2.2 m up, 1 m minimum range, body removed) never sees the ground under the rover, so a rover that has
not moved yet has NaN traversability at its own footprint; CUTE then finds every path infeasible from the start
("No feasible path"). The rover stands there, so those cells are traversable: NaN cells within `radius` m of the
rover get `fill` (CUTE's cost; 0 = best). Same idea as nodes/elevation_map.py for GBPlanner.
travel_map_raw (heuristic_travel or gsat_travel) + odom -> travel_map."""
import numpy as np
import rclpy
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from rclpy.node import Node


class TravelFill(Node):
    def __init__(self):
        super().__init__('travel_fill')
        self.radius = self.declare_parameter('radius', 2.0).value
        self.fill = self.declare_parameter('fill', 0.0).value
        self.pose = None
        self.pub = self.create_publisher(GridMap, 'travel_map', 1)
        self.create_subscription(Odometry, 'odom', lambda m: setattr(self, 'pose', m.pose.pose.position), 10)
        self.create_subscription(GridMap, 'travel_map_raw', self.cb, 1)

    def cb(self, g):
        if self.pose is not None and 'traversability' in g.layers:
            arr = g.data[g.layers.index('traversability')]
            rows, cols = arr.layout.dim[1].size, arr.layout.dim[0].size   # dims: column_index, row_index
            a = np.array(arr.data, np.float32).reshape(cols, rows).T
            res, cx, cy = g.info.resolution, g.info.pose.position.x, g.info.pose.position.y
            ur = (np.arange(rows) - g.outer_start_index) % rows
            uc = (np.arange(cols) - g.inner_start_index) % cols
            wx = (cx + g.info.length_x / 2 - (ur + 0.5) * res)[:, None]
            wy = (cy + g.info.length_y / 2 - (uc + 0.5) * res)[None, :]
            under = (np.hypot(wx - self.pose.x, wy - self.pose.y) < self.radius) & ~np.isfinite(a)
            if under.any():
                a[under] = self.fill
                arr.data = a.T.reshape(-1).tolist()
        self.pub.publish(g)


rclpy.init()
rclpy.spin(TravelFill())
