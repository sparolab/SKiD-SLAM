#!/usr/bin/env python3
"""The two grid-map repairs around CUTE's heuristic_travel (SKID_PLANNER=cute), one node per robot.

1. Height map, before heuristic_travel. The height map moves with the robot as a circular buffer.
   heuristic_travel builds each cell's 7x7 neighbourhood by adding offsets to the storage index, which is
   only right when the buffer starts at (0, 0). Otherwise the cells on the two sides of the storage seam (a
   line that stays where it is in the world, every map length) miss each other or read outside the matrix,
   and get a wrong slope, roughness and step: a line of high cost across the map. In a tunnel that line is a
   wall (Mine: the planning graph never crossed x = 9.4 m, the seam was at 10.5 m). The layers are
   therefore rolled to start index (0, 0) before heuristic_travel sees them. Not needed any more once
   heuristic_travel does this itself (a fix in CUTE, not in this repository).

     gbplanner/height_map (height_mapping_node) -> gbplanner/height_map_unwrapped (heuristic_travel)

2. Travel map, after heuristic_travel. CUTE reads traversability (a cost, 0 = best); a cell the LiDAR never
   saw is NaN and counts as blocked. The ground under a robot that has not moved yet was never seen, so
   CUTE finds every edge out of its root vertex blocked. Two kinds of NaN cells therefore get travel_fill_cost:
     - until the robot has driven travel_fill_start_m (by its odometry): all within travel_fill_radius_m of it;
     - always: those the body has stood on (vehicleLength x vehicleWidth, a cell counts by its middle).
   Everything else passes unchanged, so ground that was never seen stays blocked. Until 30 December 2026 the
   circle was filled all run long; in a mine run the Scout then got a path that ended over a ditch 0.9 m from it,
   which its LiDAR could not see, and fell in.
   Not covered: the first travel_fill_start_m, and wrong heights in the other map, gbplanner/elevation_map, which
   has a fill of its own (gbplanner_elevation_map.py).

     gbplanner/travel_map_raw (heuristic_travel) + odometry -> gbplanner/travel_map
"""
import math

import numpy as np
import rospy
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry


STEP_M = 0.1        # the way driven is added up in steps of at least this, so that noise while standing is not a way
JUMP_M = 1.0        # farther than this between two odometry messages: a jump of the odometry, not a way
STOOD_RES_M = 0.05  # grid of the ground the body has stood on


class TravelFill:
    def __init__(self):
        self.radius = float(rospy.get_param('~travel_fill_radius_m', 1.5))
        self.cost = float(rospy.get_param('~travel_fill_cost', 0.0))
        self.start_m = float(rospy.get_param('~travel_fill_start_m', 2.0))
        self.half_length = 0.5 * float(rospy.get_param('~localPlanner/vehicleLength'))
        self.half_width = 0.5 * float(rospy.get_param('~localPlanner/vehicleWidth'))
        self.offset_x = float(rospy.get_param('~sensor_offset_x', 0.0))   # LiDAR ahead of the body centre
        self.pose = None       # LiDAR, centre of the circle
        self.last = None       # body centre at the last message
        self.step_from = None  # body centre up to which the way is added up
        self.driven = 0.0
        self.stood = set()     # cells (STOOD_RES_M) that the body has covered
        self.pub = rospy.Publisher('gbplanner/travel_map', GridMap, queue_size=1)
        self.height_pub = rospy.Publisher('gbplanner/height_map_unwrapped', GridMap, queue_size=1)
        rospy.Subscriber('gbplanner/height_map', GridMap, self.on_height, queue_size=1, buff_size=1 << 24)
        rospy.Subscriber(rospy.get_param('~odometry_topic'), Odometry, self.on_odom, queue_size=2, tcp_nodelay=True)
        rospy.Subscriber('gbplanner/travel_map_raw', GridMap, self.on_map, queue_size=1, buff_size=1 << 24)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w)):
            return
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        x, y = p.x - self.offset_x * math.cos(yaw), p.y - self.offset_x * math.sin(yaw)
        if self.last is None or math.hypot(x - self.last[0], y - self.last[1]) > JUMP_M:
            if self.last is not None:
                rospy.logwarn('travel fill: the odometry jumped; the ground stood on before is forgotten')
            self.stood.clear()   # it lies elsewhere in the map now; the way driven so far stays
            self.step_from = (x, y)
        self.last = (x, y)
        step = math.hypot(x - self.step_from[0], y - self.step_from[1])
        if step >= STEP_M:
            before, self.driven, self.step_from = self.driven, self.driven + step, (x, y)
            if before < self.start_m <= self.driven:
                rospy.loginfo('travel fill: %.1f m driven, only ground the body has stood on is filled from now on',
                              self.driven)
        self.stand(x, y, yaw)
        self.pose = p

    def stand(self, x, y, yaw):
        """Remember the cells whose middle the body covers at this place."""
        reach = math.hypot(self.half_length, self.half_width)
        i = np.arange(math.floor((x - reach) / STOOD_RES_M), math.floor((x + reach) / STOOD_RES_M) + 1)
        j = np.arange(math.floor((y - reach) / STOOD_RES_M), math.floor((y + reach) / STOOD_RES_M) + 1)
        dx, dy = ((i + 0.5) * STOOD_RES_M - x)[:, None], ((j + 0.5) * STOOD_RES_M - y)[None, :]
        c, s = math.cos(yaw), math.sin(yaw)
        a, b = np.nonzero((np.abs(c * dx + s * dy) <= self.half_length) & (np.abs(c * dy - s * dx) <= self.half_width))
        self.stood.update(zip(i[a].tolist(), j[b].tolist()))

    def on_height(self, msg):
        try:
            self.unwrap(msg)
        except Exception as error:   # heuristic_travel copes with a wrapped map, with the seam artefact
            rospy.logerr_throttle(5.0, 'height map unwrap: %s' % error)
        self.height_pub.publish(msg)

    @staticmethod
    def unwrap(msg):
        """Roll every layer so that the circular buffer starts at (0, 0); the map itself is unchanged."""
        outer, inner = msg.outer_start_index, msg.inner_start_index   # first row, first column
        if not outer and not inner:
            return
        for layer in msg.data:
            cols, rows = layer.layout.dim[0].size, layer.layout.dim[1].size   # column_index, row_index
            cells = np.array(layer.data, np.float32).reshape(cols, rows)       # stored column-major
            layer.data = np.roll(cells, (-inner, -outer), axis=(0, 1)).reshape(-1).tolist()
        msg.outer_start_index = msg.inner_start_index = 0

    def on_map(self, msg):
        pose = self.pose
        if pose is not None and 'traversability' in msg.layers:
            try:
                self.fill(msg, pose)
            except Exception as error:   # pass the map on unchanged rather than starve the planner
                rospy.logerr_throttle(5.0, 'travel fill: %s' % error)
        self.pub.publish(msg)

    def fill(self, msg, pose):
        layer = msg.data[msg.layers.index('traversability')]
        cols, rows = layer.layout.dim[0].size, layer.layout.dim[1].size   # column_index, row_index
        cost = np.array(layer.data, np.float32).reshape(cols, rows).T      # stored column-major
        res = msg.info.resolution
        # Row r (after undoing the circular buffer) is at x = centre + length_x / 2 - (r + 0.5) res; columns along -y.
        row = (np.arange(rows) - msg.outer_start_index) % rows
        col = (np.arange(cols) - msg.inner_start_index) % cols
        x = (msg.info.pose.position.x + msg.info.length_x / 2.0 - (row + 0.5) * res)[:, None]
        y = (msg.info.pose.position.y + msg.info.length_y / 2.0 - (col + 0.5) * res)[None, :]
        unseen = ~np.isfinite(cost)
        under = np.zeros_like(unseen)
        if self.driven < self.start_m:
            under = unseen & (np.hypot(x - pose.x, y - pose.y) < self.radius)
        i = np.floor(x[:, 0] / STOOD_RES_M).astype(int).tolist()
        j = np.floor(y[0] / STOOD_RES_M).astype(int).tolist()
        stood = self.stood
        for r, k in zip(*(a.tolist() for a in np.nonzero(unseen & ~under))):
            if (i[r], j[k]) in stood:
                under[r, k] = True
        if under.any():
            cost[under] = self.cost
            layer.data = cost.T.reshape(-1).tolist()


if __name__ == '__main__':
    rospy.init_node('gbplanner_travel_fill')
    TravelFill()
    rospy.spin()
