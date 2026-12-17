#!/usr/bin/env python3
"""The two grid-map repairs around CUTE's heuristic_travel (SKID_PLANNER=cute), one node per robot.

1. Height map, before heuristic_travel. The height map moves with the robot as a circular buffer.
   heuristic_travel builds each cell's 7x7 neighbourhood by adding offsets to the storage index, which is
   only right when the buffer starts at (0, 0). Otherwise the cells on the two sides of the storage seam (a
   line that stays where it is in the world, every map length) miss each other or read outside the matrix,
   and get a wrong slope, roughness and step: a line of high cost across the map. In a tunnel that line is a
   wall (Large Mine: the planning graph never crossed x = 9.4 m, the seam was at 10.5 m). The layers are
   therefore rolled to start index (0, 0) before heuristic_travel sees them. Not needed any more once
   heuristic_travel does this itself (integration_20261213/gbcute/cute_heuristic_travel_buffer_seam.patch).

     gbplanner/height_map (height_mapping_node) -> gbplanner/height_map_unwrapped (heuristic_travel)

2. Travel map, after heuristic_travel. CUTE reads traversability (a cost, 0 = best); a cell the LiDAR never
   saw is NaN and counts as blocked. The ground under a robot that has not moved yet was never seen, so
   CUTE finds every edge out of its root vertex blocked. The robot stands there: NaN cells within
   travel_fill_radius_m of it get travel_fill_cost. Everything else passes unchanged.

     gbplanner/travel_map_raw (heuristic_travel) + odometry -> gbplanner/travel_map
"""
import numpy as np
import rospy
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry


class TravelFill:
    def __init__(self):
        self.radius = float(rospy.get_param('~travel_fill_radius_m', 1.5))
        self.cost = float(rospy.get_param('~travel_fill_cost', 0.0))
        self.pose = None
        self.pub = rospy.Publisher('gbplanner/travel_map', GridMap, queue_size=1)
        self.height_pub = rospy.Publisher('gbplanner/height_map_unwrapped', GridMap, queue_size=1)
        rospy.Subscriber('gbplanner/height_map', GridMap, self.on_height, queue_size=1, buff_size=1 << 24)
        rospy.Subscriber(rospy.get_param('~odometry_topic'), Odometry, self.on_odom, queue_size=2, tcp_nodelay=True)
        rospy.Subscriber('gbplanner/travel_map_raw', GridMap, self.on_map, queue_size=1, buff_size=1 << 24)

    def on_odom(self, msg):
        self.pose = msg.pose.pose.position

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
        under = (np.hypot(x - pose.x, y - pose.y) < self.radius) & ~np.isfinite(cost)
        if under.any():
            cost[under] = self.cost
            layer.data = cost.T.reshape(-1).tolist()


if __name__ == '__main__':
    rospy.init_node('gbplanner_travel_fill')
    TravelFill()
    rospy.spin()
