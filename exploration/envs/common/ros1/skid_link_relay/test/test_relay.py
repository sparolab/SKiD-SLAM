#!/usr/bin/env python3
# Three fake robots publish keyframes (broadcast) and scan requests to r2 (directed). Checks the fan-out, that no
# other topic is forwarded, and link_log.csv.
import csv
import itertools
import time
import unittest

import rospy
import rostest
from std_msgs.msg import String

ROBOTS = ["r1", "r2", "r3"]
CONTRACT = ["keyframe", "transform", "coop_known", "coop_self", "coop_status"] + \
    [p + b for p in ("scan_req_to_", "scan_resp_to_") for b in ROBOTS]
N = 3


class RelayTest(unittest.TestCase):
    def test_fanout(self):
        got = {}

        def recorder(topic):
            return lambda m: got.setdefault(topic, []).append(m.data)

        # Every delivered topic the relay could create, contract names and the decoys.
        names = CONTRACT + ["foo", "scan_req", "scan_resp"]
        subs = [rospy.Subscriber("/%s/skid/link/%s/%s" % (b, a, n), String, recorder("/%s/skid/link/%s/%s" % (b, a, n)))
                for a, b in itertools.permutations(ROBOTS, 2) for n in names]
        subs += [rospy.Subscriber("/%s/skid/link/%s/%s" % (a, a, n), String, recorder("/%s/skid/link/%s/%s" % (a, a, n)))
                 for a in ROBOTS for n in names]

        sends = [("r1", "keyframe"), ("r2", "keyframe"), ("r3", "keyframe"),
                 ("r1", "scan_req_to_r2"), ("r3", "scan_req_to_r2")]
        decoys = [("r1", "foo"), ("r2", "scan_req_to_r2"), ("r3", "scan_resp_to_r3")]
        pubs = {s: rospy.Publisher("/%s/skid/out/%s" % s, String, queue_size=10) for s in sends + decoys}
        local = rospy.Publisher("/r1/skid/scan_req", String, queue_size=10)  # robot-local, never relayed

        deadline = time.time() + 20
        while time.time() < deadline and not all(pubs[s].get_num_connections() > 0 for s in sends):
            time.sleep(0.1)
        for s in sends:
            self.assertGreater(pubs[s].get_num_connections(), 0, "relay does not subscribe %s" % (s,))
        for s in decoys:
            self.assertEqual(pubs[s].get_num_connections(), 0, "relay subscribes %s" % (s,))
        self.assertEqual(local.get_num_connections(), 0)

        for i in range(N):
            for s in sends + decoys:
                pubs[s].publish(String(data="%s/%s/%d" % (s[0], s[1], i)))
            local.publish(String(data="local/%d" % i))
            time.sleep(0.4)
        time.sleep(2.0)

        expected = {}
        for a in ROBOTS:
            for b in ROBOTS:
                if a != b:
                    expected["/%s/skid/link/%s/keyframe" % (b, a)] = ["%s/keyframe/%d" % (a, i) for i in range(N)]
        for a in ("r1", "r3"):
            expected["/r2/skid/link/%s/scan_req_to_r2" % a] = ["%s/scan_req_to_r2/%d" % (a, i) for i in range(N)]
        self.assertEqual(got, expected)

        # Only these delivered topics exist.
        link_topics = {t for t, _ in rospy.get_published_topics() if "/skid/link/" in t}
        self.assertEqual(link_topics, set(expected))

        with open(rospy.get_param("/link_log_path")) as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), 3 * 2 * N + 2 * N)
        self.assertEqual(list(rows[0].keys()), ["t", "src", "dst", "name", "bytes", "delivered"])
        self.assertTrue(all(r["delivered"] == "1" for r in rows))
        pairs = sorted((r["src"], r["dst"], r["name"]) for r in rows)
        want = sorted([(a, b, "keyframe") for a, b in itertools.permutations(ROBOTS, 2)] * N +
                      [(a, "r2", "scan_req_to_r2") for a in ("r1", "r3")] * N)
        self.assertEqual(pairs, want)
        for r in rows:  # std_msgs/String on the wire: 4-byte length + characters
            self.assertEqual(int(r["bytes"]), 4 + len("%s/%s/0" % (r["src"], r["name"])))


if __name__ == "__main__":
    rospy.init_node("test_relay")
    rostest.rosrun("skid_link_relay", "relay_fanout", RelayTest)
