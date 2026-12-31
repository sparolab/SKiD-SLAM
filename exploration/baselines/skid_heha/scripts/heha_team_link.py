#!/usr/bin/env python3
"""The server side of HEHA's link (heha_link.py), one node beside the team HEHA.

1. Adapters, always: what the link delivered to the server robot goes to the team HEHA's topics and HEHA's waypoints
   of the other robots go to the server's outbox:
       /<server>/skid/link/<r>/heha_odom_to_<server>  ->  <prefix>/<r>/state_estimation
       /<server>/skid/link/<r>/heha_scan_to_<server>  ->  <prefix>/<r>/registered_scan
       <prefix>/<r>/way_point                         ->  /<server>/skid/out/heha_wp_to_<r>
   Messages are copied as they are, in the order they arrive.
2. link=ideal (SKID_HEHA_LINK=ideal): this node is the link for HEHA's names. Every message of an outbox is
   delivered at once to the robot in its name (HEHA's own assumption: the server always hears every robot), and
   written to <log_dir>/heha_link_log.csv with the columns of the relay's link_log.csv (t,src,dst,name,bytes,delivered).
   link=relay: skid_link_relay carries and logs them (link_log.csv); this node does not touch the outboxes.
3. A record of the team HEHA's load, with a log_dir: <log_dir>/heha_planner_status.csv, one row per planning cycle from the
   planner's own status message: t (s, run time), perception_ms (wall time it took for its last map message), planning_ms
   (wall time of this cycle), map_age_s (run time since that map).
4. ~park (relative poses unknown, SKID_HEHA_FRAMES=merge): the team HEHA plans only once every robot of its list has a pose.
   While no odometry of a robot has reached the server, this node gives the team HEHA that robot's parking pose, once a
   second, the one its own bridge sends before the merge (heha_link.parking). It is made of the team map's box alone and says
   nothing about the robot. Without it the server robot stands until the first message of every other one comes over the
   link: in a scene whose robots start out of reach of each other, until they happen to come near.
"""
import os
import struct
import sys
import threading

import rospy
import yaml
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import heha_link  # noqa: E402

TYPES = {'odom': Odometry, 'scan': PointCloud2, 'waypoint': PointStamped}
QUEUE = {'odom': 200, 'scan': 50, 'waypoint': 20}


class Copy:
    """One topic copied to another without reading the payload (rospy.AnyMsg in, the same bytes out)."""

    def __init__(self, kind, src, dst, on_message=None):
        self.kind, self.on_message = kind, on_message
        self.pub = rospy.Publisher(dst, TYPES[kind], queue_size=QUEUE[kind])
        self.sub = rospy.Subscriber(src, rospy.AnyMsg, self.copy, queue_size=QUEUE[kind], buff_size=2 ** 24)

    def copy(self, msg):
        out = TYPES[self.kind]()
        out.deserialize(msg._buff)
        self.pub.publish(out)
        if self.on_message:
            self.on_message(len(msg._buff))


def planner_status(data):
    """(perception_ms, planning_ms, map_age) from the bytes of HEHA's PlannerStatus: they follow the header."""
    frame = struct.unpack_from('<I', data, 12)[0]          # seq, secs, nsecs; then the frame's length and name
    return struct.unpack_from('<3f', data, 16 + frame)


def record_status(topic, path):
    log = open(path, 'w', buffering=1)
    log.write('t,perception_ms,planning_ms,map_age_s\n')

    def write(msg):
        log.write('%.3f,%.1f,%.1f,%.3f\n' % ((rospy.get_time(),) + planner_status(msg._buff)))
    return rospy.Subscriber(topic, rospy.AnyMsg, write, queue_size=50)


class Park:
    """The parking pose of every robot the server has not heard yet."""

    def __init__(self, prefix, copies):
        self.prefix, self.waiting, self.low, self.height = prefix, {}, None, {}
        for copy, r in copies:
            self.waiting[r] = copy.pub
            copy.on_message = lambda _, r=r: self.waiting.pop(r, None)
        rospy.Timer(rospy.Duration(1.0), self.park)

    def ready(self):
        """the box and the sensor heights are parameters the team's mapping node sets when it starts"""
        if self.low is None:
            low = rospy.get_param(self.prefix + '/mapping_node/bounds/min', None)
            path = rospy.get_param(self.prefix + '/mapping_node/params_file', None)
            if low is None or path is None:
                return False
            with open(path) as f:
                config = yaml.safe_load(f)['/**']['ros__parameters']
            for r in self.waiting:
                given = rospy.get_param('/%s/heha_robot_bridge/sensor_height' % r, None)   # as its bridge reads it
                self.height[r] = float(config[r]['sensor_height'] if given is None else given)
            self.low = low
        return True

    def park(self, _):
        if not self.waiting or not self.ready():
            return
        for r, pub in list(self.waiting.items()):
            msg = Odometry()
            msg.header.stamp, msg.header.frame_id, msg.child_frame_id = rospy.Time.now(), 'map', r + '/heha_sensor'
            p = msg.pose.pose
            p.position.x, p.position.y, p.position.z = heha_link.parking(self.low, self.height[r])
            p.orientation.w = 1.0
            pub.publish(msg)


def main():
    rospy.init_node('heha_team_link')
    prefix = rospy.get_param('~prefix', '/heha')
    members = heha_link.names(rospy.get_param('~robots'))
    server = rospy.get_param('~server_robot', members[0])
    link = rospy.get_param('~link')
    if link not in ('ideal', 'relay'):
        raise ValueError('link must be ideal or relay')
    copies = [Copy(kind, src, dst) for kind, src, dst in heha_link.server_adapters(prefix, members, server)]
    if rospy.get_param('~park', False):
        odometry = [c for c in copies if c.kind == 'odom']
        park = Park(prefix, zip(odometry, [r for r in members if r != server]))  # noqa: F841
    log_dir = rospy.get_param('~log_dir', '')
    if log_dir:
        os.makedirs(log_dir, exist_ok=True)
        status = record_status(prefix + '/planner/status', os.path.join(log_dir, 'heha_planner_status.csv'))  # noqa: F841
    if link == 'ideal':
        log, lock = None, threading.Lock()
        if log_dir:
            log = open(os.path.join(log_dir, 'heha_link_log.csv'), 'w', buffering=1)
            log.write('t,src,dst,name,bytes,delivered\n')

        def logger(src, dst, name):
            def write(size):
                if log:
                    with lock:
                        log.write('%.6f,%s,%s,%s,%d,1\n' % (rospy.get_time(), src, dst, name, size))
            return write

        # mate poses are read directly with this link (HEHA's assumption): only the server gets odometry
        for kind, src, dst, name in heha_link.routes(members, server, mask=False):
            copies.append(Copy(kind, heha_link.outbox(src, name), heha_link.inbox(dst, src, name),
                               logger(src, dst, name)))
    rospy.loginfo('heha_team_link: server %s, link %s, %d topics copied', server, link, len(copies))
    rospy.spin()


if __name__ == '__main__':
    main()
