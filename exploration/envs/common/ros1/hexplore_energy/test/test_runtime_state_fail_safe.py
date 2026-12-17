#!/usr/bin/env python3

import threading
import time
import unittest

import rospy
import rostest
from nav_msgs.msg import Odometry
from std_msgs.msg import Int8

from hexplore_energy.msg import PowerBreakdown


class RuntimeStateFailSafeTest(unittest.TestCase):
    def setUp(self):
        self._lock = threading.Lock()
        self._stop = None
        self._power = None
        self._publish_enabled = False
        self._shutdown = False
        self._stop_sub = rospy.Subscriber(
            "/robot1/final_stop", Int8, self._stop_callback, queue_size=20
        )
        self._power_sub = rospy.Subscriber(
            "/robot1/power_breakdown",
            PowerBreakdown,
            self._power_callback,
            queue_size=20,
        )
        self._odom_pub = rospy.Publisher(
            "/robot1/state_estimation", Odometry, queue_size=10
        )
        self._thread = threading.Thread(target=self._publish_odometry, daemon=True)
        self._thread.start()

    def tearDown(self):
        self._shutdown = True
        self._thread.join(timeout=2.0)
        self._stop_sub.unregister()
        self._power_sub.unregister()

    def _stop_callback(self, message):
        with self._lock:
            self._stop = message.data

    def _power_callback(self, message):
        with self._lock:
            self._power = message

    def _publish_odometry(self):
        while not self._shutdown and not rospy.is_shutdown():
            with self._lock:
                enabled = self._publish_enabled
            if enabled:
                message = Odometry()
                message.header.stamp = rospy.Time.now()
                message.header.frame_id = "map"
                message.child_frame_id = "robot1/base_link"
                message.pose.pose.orientation.w = 1.0
                self._odom_pub.publish(message)
            time.sleep(0.02)

    def _set_publish_enabled(self, enabled):
        with self._lock:
            self._publish_enabled = enabled

    def _snapshot(self):
        with self._lock:
            return self._stop, self._power

    def _wait_for(self, predicate, description, timeout=8.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if predicate():
                return
            time.sleep(0.02)
        self.fail("timed out waiting for " + description)

    def test_startup_stale_and_recovery_are_fail_closed(self):
        # No odometry has ever been published. The energy node must emit a
        # bounded startup hold rather than a perpetual permissive heartbeat.
        self._wait_for(
            lambda: self._snapshot()[0] == 2
            and self._snapshot()[1] is not None
            and self._snapshot()[1].runtime_mode == "pending",
            "startup provider-missing full stop",
        )

        self._set_publish_enabled(True)
        self._wait_for(
            lambda: self._snapshot()[0] == 0
            and self._snapshot()[1] is not None
            and self._snapshot()[1].runtime_mode == "aede_kinematic",
            "fresh executed-state recovery",
        )

        self._set_publish_enabled(False)
        self._wait_for(
            lambda: self._snapshot()[0] == 2,
            "selected provider stale full stop",
        )

        self._set_publish_enabled(True)
        self._wait_for(
            lambda: self._snapshot()[0] == 0,
            "stale-provider recovery stop release",
        )


if __name__ == "__main__":
    rospy.init_node("test_runtime_state_fail_safe", anonymous=True)
    rostest.rosrun(
        "hexplore_energy",
        "runtime_state_fail_safe",
        RuntimeStateFailSafeTest,
    )
