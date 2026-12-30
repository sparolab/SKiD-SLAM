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
"""
import os
import struct
import sys
import threading

import rospy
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


def main():
    rospy.init_node('heha_team_link')
    prefix = rospy.get_param('~prefix', '/heha')
    members = heha_link.names(rospy.get_param('~robots'))
    server = rospy.get_param('~server_robot', members[0])
    link = rospy.get_param('~link')
    if link not in ('ideal', 'relay'):
        raise ValueError('link must be ideal or relay')
    copies = [Copy(kind, src, dst) for kind, src, dst in heha_link.server_adapters(prefix, members, server)]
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
