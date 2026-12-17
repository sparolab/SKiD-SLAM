#!/usr/bin/env python3
"""Regression test: a lost battery safety stream fails closed in the node."""

import threading
import time
import unittest

import rospy
import rostest
from std_msgs.msg import Int8


class StopArbiterNodeIntegrationTest(unittest.TestCase):

    def setUp(self):
        self._condition = threading.Condition()
        self._samples = []
        self._subscriber = rospy.Subscriber(
            "/arbiter_test/final_stop", Int8, self._on_stop, queue_size=20)
        self._publisher = rospy.Publisher(
            "/arbiter_test/battery_stop", Int8, queue_size=1, latch=True)

    def _on_stop(self, message):
        with self._condition:
            self._samples.append((time.monotonic(), int(message.data)))
            self._condition.notify_all()

    def _wait_for_level_after(self, level, after, timeout):
        deadline = time.monotonic() + timeout
        with self._condition:
            while time.monotonic() < deadline:
                if any(stamp >= after and value == level
                       for stamp, value in self._samples):
                    return True
                self._condition.wait(deadline - time.monotonic())
        return False

    def test_default_battery_stale_policy_is_full_stop(self):
        deadline = time.monotonic() + 3.0
        while self._publisher.get_num_connections() < 1:
            self.assertLess(time.monotonic(), deadline,
                            "battery input subscriber did not connect")
            time.sleep(0.02)

        published_at = time.monotonic()
        self._publisher.publish(Int8(data=0))
        self.assertTrue(
            self._wait_for_level_after(0, published_at, 1.0),
            "fresh battery stop=0 was not forwarded")
        self.assertTrue(
            self._wait_for_level_after(2, published_at + 0.9, 2.0),
            "stale battery stream did not fail closed with stop=2")


if __name__ == "__main__":
    rospy.init_node("test_stop_arbiter_node_integration")
    rostest.rosrun(
        "hexplore_energy",
        "stop_arbiter_node_integration",
        StopArbiterNodeIntegrationTest,
    )
