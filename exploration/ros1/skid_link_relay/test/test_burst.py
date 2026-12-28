#!/usr/bin/env python3
# A burst of N messages on an outbox topic the relay has not seen before must all reach the teammate, in order.
# Before the hold (new_topic_hold_s), the delivered topic was advertised on the first message and the burst was
# published before the teammate's subscriber had connected: only the latched last message arrived (the first scan
# requests of every robot pair were lost this way and timed out after scan_timeout_s).
import time
import unittest

import rospy
import rostest
from std_msgs.msg import String

N = 60


class BurstTest(unittest.TestCase):
    def test_burst_on_a_new_topic(self):
        got = []
        sub = rospy.Subscriber("/r1/skid/link/r3/scan_req_to_r1", String, lambda m: got.append(m.data))
        pub = rospy.Publisher("/r3/skid/out/scan_req_to_r1", String, queue_size=2 * N)
        deadline = time.time() + 20
        while time.time() < deadline and pub.get_num_connections() == 0:
            time.sleep(0.05)
        self.assertGreater(pub.get_num_connections(), 0, "relay does not subscribe the outbox")
        for i in range(N):  # back to back, as merge nodes send one check's requests
            pub.publish(String(data=str(i)))
        deadline = time.time() + 10
        while time.time() < deadline and len(got) < N:
            time.sleep(0.05)
        time.sleep(0.5)
        self.assertEqual(got, [str(i) for i in range(N)])
        sub.unregister()


if __name__ == "__main__":
    rospy.init_node("test_relay_burst")
    rostest.rosrun("skid_link_relay", "relay_burst", BurstTest)
