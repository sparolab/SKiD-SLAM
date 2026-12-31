#!/usr/bin/env python3
"""MGGPlanner's graph exchange into one robot (SKID_MGG_LINK=relay|ideal|rssi), in place of upstream's topic_tools
relays.

mode relay (the link of this stack): each MGGPlanner sends its graph to its outbox /<mate>/skid/out/mgg_graph (remap
     in mgg.launch); skid_link_relay carries it under its link rule (SKID_RELAY_LINK_MODE: queue while the link is
     down, dropped after its time limit; bytes in link_log.csv) to /<robot>/skid/link/<mate>/mgg_graph, which this
     node hands to the planner. No other path between two robots exists in this mode.
mode ideal | rssi: this node reads /<mate>/neighbour_graph_out directly and decides itself
     (mgg_link.LinkGate; rssi from /sionna_observation/links, skid_rf_sim/SionnaLinkObservation: tx <mate>, rx <robot>).
     ideal is upstream's assumption: every message arrives.
Out  /<robot>/neighbour_graph_in
~fence_parameters: '' or the scene_fence node of this robot; without its polygon the run is stopped.
Log: <log_dir>/<robot>_mgg_graph_link.jsonl, one line per message (sender, bytes, vertices and edges, delivered,
reason).
"""
import json
import os
import sys

import roslib.message
import rospy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mgg_frames  # noqa: E402
import mgg_link  # noqa: E402


class GraphRelay:
    def __init__(self):
        self.robot = rospy.get_param('~robot')
        mates = [r for r in mgg_frames.robot_list(rospy.get_param('~teammates', '')) if r != self.robot]
        mode = rospy.get_param('~mode', 'ideal')
        self.relayed = mode == 'relay'   # skid_link_relay decided already: everything that arrives is delivered
        self.gate = mgg_link.LinkGate('ideal' if self.relayed else mode, rospy.get_param('~min_dbm', -70.0),
                                      rospy.get_param('~max_age_s', 2.0), rospy.get_param('~budget_bytes_per_s', 0.0))
        self.pub = None
        self.log = None
        log_dir = rospy.get_param('~log_dir', '')
        if log_dir:
            os.makedirs(log_dir, exist_ok=True)
            self.log = open(os.path.join(log_dir, '%s_mgg_graph_link.jsonl' % self.robot), 'a', buffering=1)
        if self.gate.mode == 'rssi':
            from skid_rf_sim.msg import SionnaLinkObservation
            rospy.Subscriber('/sionna_observation/links', SionnaLinkObservation, self.on_link, queue_size=50)
        for mate in mates:
            rospy.Subscriber(mgg_link.source_topic(mode, self.robot, mate), rospy.AnyMsg, self.on_graph,
                             callback_args=mate, queue_size=5, buff_size=2 ** 24)

    def on_link(self, msg):
        if msg.rx_id == self.robot and msg.status == 'VALID':
            self.gate.observe(msg.tx_id, rospy.get_time(), msg.simulated_rx_power_dbm)

    def on_graph(self, raw, mate):
        size = len(raw._buff)
        cls = roslib.message.get_message_class(raw._connection_header['type'])
        msg = cls().deserialize(raw._buff)
        if self.pub is None:
            self.pub = rospy.Publisher('/%s/neighbour_graph_in' % self.robot, cls, queue_size=5)
            rospy.sleep(0.5)  # let MGGPlanner's subscriber connect before the first message
        now = rospy.get_time()
        deliver, reason = self.gate.decide(mate, now, size)
        if self.relayed:
            reason = 'relay'
        if deliver:
            self.pub.publish(msg)
        if self.log:
            self.log.write(json.dumps(dict(stamp=now, sender=mate, receiver=self.robot, bytes=size,
                                           vertices=len(msg.vertices), edges=len(msg.edges), delivered=deliver,
                                           reason=reason)) + '\n')


if __name__ == '__main__':
    rospy.init_node('mgg_graph_relay')
    # The planner takes the scene fence when it comes and says nothing when none does. roslaunch sets every parameter before it
    # starts a node: a scene_fence without its polygon is not there.
    fence = rospy.get_param('~fence_parameters', '')
    if fence and not rospy.has_param(fence + '/keep_in'):
        rospy.logfatal('mgg_graph_relay: the run has a scene fence for this robot, but there is no scene_fence node with its polygon '
                       'under %s: stopped, not run without the border', fence)
        sys.exit(1)
    GraphRelay()
    rospy.spin()
