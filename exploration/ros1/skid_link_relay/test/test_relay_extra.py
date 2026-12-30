#!/usr/bin/env python3
# extra_broadcast (SKID_RELAY_EXTRA_BROADCAST): the named topic is carried to every teammate and logged with its
# bytes like a fixed name; a name that was not given still is not carried, and the fixed names still are.
# extra_directed (SKID_RELAY_EXTRA_DIRECTED): <prefix><b> is carried to robot b only; a name for a robot outside the
# team, for the sender itself, or with a prefix that was not given is not carried.
import csv
import itertools
import time
import unittest

import rospy
import rostest
from std_msgs.msg import String

ROBOTS = ["r1", "r2", "r3"]
N = 3


class RelayExtraTest(unittest.TestCase):
    def test_extra_name(self):
        got = {}

        def recorder(topic):
            return lambda m: got.setdefault(topic, []).append(m.data)

        names = ["mgg_graph", "keyframe", "other_graph", "heha_scan_to_r1", "heha_scan_to_r2", "heha_scan_to_r9",
                 "heha_wp_to_r2"]
        subs = [rospy.Subscriber("/%s/skid/link/%s/%s" % (b, a, n), String, recorder("/%s/skid/link/%s/%s" % (b, a, n)))
                for a, b in itertools.product(ROBOTS, ROBOTS) for n in names]
        sends = [("r1", "mgg_graph"), ("r2", "mgg_graph"), ("r3", "keyframe"), ("r2", "heha_scan_to_r1")]
        decoys = [("r1", "other_graph"), ("r1", "heha_scan_to_r1"), ("r1", "heha_scan_to_r9"), ("r1", "heha_wp_to_r2")]
        directed = {"heha_scan_to_r1": "r1"}
        pubs = {s: rospy.Publisher("/%s/skid/out/%s" % s, String, queue_size=10) for s in sends + decoys}
        deadline = time.time() + 20
        while time.time() < deadline and not all(pubs[s].get_num_connections() > 0 for s in sends):
            time.sleep(0.1)
        for s in sends:
            self.assertGreater(pubs[s].get_num_connections(), 0, "relay does not subscribe %s" % (s,))
        for s in decoys:
            self.assertEqual(pubs[s].get_num_connections(), 0, "relay subscribes %s" % (s,))
        for i in range(N):
            for s in sends + decoys:
                pubs[s].publish(String(data="%s/%s/%d" % (s[0], s[1], i)))
            time.sleep(0.4)
        time.sleep(2.0)

        expected = {}
        for a, n in sends:
            for b in ROBOTS:
                if a != b and directed.get(n, b) == b:
                    expected["/%s/skid/link/%s/%s" % (b, a, n)] = ["%s/%s/%d" % (a, n, i) for i in range(N)]
        self.assertEqual(got, expected)
        self.assertEqual({t for t, _ in rospy.get_published_topics() if "/skid/link/" in t}, set(expected))

        with open(rospy.get_param("/link_log_path")) as f:
            rows = list(csv.DictReader(f))
        graph = [r for r in rows if r["name"] == "mgg_graph"]
        self.assertEqual(len(graph), 2 * 2 * N)   # two senders, two teammates each
        self.assertEqual({(r["src"], r["dst"]) for r in graph}, {("r1", "r2"), ("r1", "r3"), ("r2", "r1"), ("r2", "r3")})
        self.assertTrue(all(int(r["bytes"]) > 0 and r["delivered"] == "1" for r in graph))
        scan = [r for r in rows if r["name"] == "heha_scan_to_r1"]
        self.assertEqual(len(scan), N)            # one receiver
        self.assertEqual({(r["src"], r["dst"]) for r in scan}, {("r2", "r1")})
        self.assertTrue(all(int(r["bytes"]) > 0 and r["delivered"] == "1" for r in scan))
        self.assertEqual({r["name"] for r in rows}, {"mgg_graph", "keyframe", "heha_scan_to_r1"})
        del subs


if __name__ == "__main__":
    rospy.init_node("relay_extra_test")
    rostest.rosrun("skid_link_relay", "relay_extra_broadcast", RelayExtraTest)
