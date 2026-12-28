#!/usr/bin/env python3
"""Graph-refresh diagnostics must not weaken the two-marker safety guard."""

import threading
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry, Path
from rosgraph_msgs.msg import Log
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker


NAMESPACE = "/tare_graph_refresh_diagnostics"
PLANNER_NAME = NAMESPACE + "/tare_graph_return_planner"
REFRESH_PREFIX = "TARE graph refresh:"
ROUTE_EDGES = (
    ((0.0, 0.0), (1.0, 0.0)),
    ((1.0, 0.0), (2.0, 0.0)),
    ((2.0, 0.0), (3.0, 0.0)),
)
BASE_EDGES = ROUTE_EDGES + (((1.0, 0.0), (1.0, 1.0)),)
ADDED_EDGE = (((2.0, 0.0), (2.0, 1.0)),)


class TareGraphRefreshDiagnosticsTest(unittest.TestCase):
    def setUp(self):
        self._lock = threading.Lock()
        self._latest = {}
        self._logs = []
        self._return_active = False
        self._subscribers = [
            self._subscribe("valid", Bool, "energy_return_route_valid"),
            self._subscribe("route", Path, "energy_return_route"),
            rospy.Subscriber("/rosout", Log, self._log_callback, queue_size=100),
        ]
        self._graph_pub = rospy.Publisher(
            NAMESPACE + "/sensor_coverage_planner/keypose_graph_edge_marker",
            Marker,
            queue_size=2,
        )
        self._odom_pub = rospy.Publisher(
            NAMESPACE + "/fixture_odometry", Odometry, queue_size=5
        )
        self._charger_pub = rospy.Publisher(
            NAMESPACE + "/fixture_charger_pose", PoseStamped, queue_size=5
        )
        self._active_pub = rospy.Publisher(
            NAMESPACE + "/energy_return_active", Bool, queue_size=5
        )
        self._publishers = (
            self._graph_pub,
            self._odom_pub,
            self._charger_pub,
            self._active_pub,
        )
        self._wait_for(
            lambda: all(pub.get_num_connections() for pub in self._publishers)
            and all(sub.get_num_connections() for sub in self._subscribers),
            "fixture topic connections",
        )
        self._settle(0.3)

    def tearDown(self):
        for subscriber in self._subscribers:
            subscriber.unregister()
        for publisher in self._publishers:
            publisher.unregister()

    def _subscribe(self, key, message_type, relative_topic):
        def callback(message):
            with self._lock:
                self._latest[key] = message

        return rospy.Subscriber(
            NAMESPACE + "/" + relative_topic,
            message_type,
            callback,
            queue_size=20,
        )

    def _log_callback(self, message):
        if message.name == PLANNER_NAME:
            with self._lock:
                self._logs.append(message)

    def _message(self, key):
        with self._lock:
            return self._latest.get(key)

    def _log_count(self):
        with self._lock:
            return len(self._logs)

    def _logs_since(self, index):
        with self._lock:
            return list(self._logs[index:])

    def _publish_inputs(self):
        stamp = rospy.Time.now()
        odometry = Odometry()
        odometry.header.stamp = stamp
        odometry.header.frame_id = "map"
        odometry.child_frame_id = "tare_graph_refresh_diagnostics/base_link"
        odometry.pose.pose.position.x = 3.0
        odometry.pose.pose.orientation.w = 1.0
        self._odom_pub.publish(odometry)

        charger = PoseStamped()
        charger.header.stamp = stamp
        charger.header.frame_id = "map"
        charger.pose.orientation.w = 1.0
        self._charger_pub.publish(charger)
        self._active_pub.publish(Bool(data=self._return_active))

    def _publish_graph(self, edges, frame="map"):
        marker = Marker()
        marker.header.stamp = rospy.Time.now()
        marker.header.frame_id = frame
        marker.ns = "graph_refresh_fixture"
        marker.id = 0
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.05
        marker.color.a = 1.0
        for start, end in edges:
            marker.points.extend(
                (Point(x=start[0], y=start[1]), Point(x=end[0], y=end[1]))
            )
        self._graph_pub.publish(marker)

    def _wait_for(self, predicate, description, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            self._publish_inputs()
            if predicate():
                return
            time.sleep(0.02)
        self.fail("timed out waiting for " + description)

    def _settle(self, duration, expected_valid=None):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline and not rospy.is_shutdown():
            self._publish_inputs()
            if expected_valid is not None:
                message = self._message("valid")
                self.assertIsNotNone(message)
                self.assertEqual(message.data, expected_valid)
            time.sleep(0.02)

    def _wait_route(self, valid):
        self._wait_for(
            lambda: self._message("valid") is not None
            and self._message("valid").data == valid
            and self._message("route") is not None
            and bool(self._message("route").poses) == valid,
            "route validity to become " + str(valid),
        )
        self.assertEqual(self._message("route").header.frame_id, "map")

    def _assert_refresh_log(self, log_start, level, active, description):
        expected = (
            "TARE graph refresh: removed_accepted_edges=1 frame=map "
            "return_active=" + str(active).lower() + "; " + description
        )
        self._wait_for(
            lambda: any(
                log.level == level and expected in log.msg
                for log in self._logs_since(log_start)
            ),
            "context-specific graph refresh diagnostic: " + expected,
        )
        self._settle(0.15)
        refresh_logs = [
            log for log in self._logs_since(log_start)
            if REFRESH_PREFIX in log.msg
        ]
        self.assertTrue(refresh_logs)
        self.assertTrue(all(log.level == level for log in refresh_logs))
        self.assertFalse(any(
            "removed an accepted edge or changed frame" in log.msg
            for log in self._logs_since(log_start)
        ))

    def test_refresh_diagnostics_preserve_fail_closed_behavior(self):
        self._wait_route(False)
        self._publish_graph(BASE_EDGES)
        self._settle(0.3, expected_valid=False)
        self._publish_graph(BASE_EDGES)
        self._wait_route(True)

        # Additions do not remove accepted edges or produce a refresh alarm.
        log_start = self._log_count()
        expanded = BASE_EDGES + ADDED_EDGE
        self._publish_graph(expanded)
        self._settle(0.3, expected_valid=True)
        self._publish_graph(expanded)
        self._settle(0.3, expected_valid=True)
        self.assertFalse(any(
            REFRESH_PREFIX in log.msg
            or "removed an accepted edge or changed frame" in log.msg
            for log in self._logs_since(log_start)
        ))

        # Even removal of a branch outside the robot-to-charger route must
        # invalidate the entire accepted graph. During exploration this is
        # accurately reported as an INFO cache refresh, not an active return.
        reduced = ROUTE_EDGES + ADDED_EDGE
        log_start = self._log_count()
        self._publish_graph(reduced)
        self._assert_refresh_log(
            log_start, Log.INFO, False,
            "invalidating cached graph and waiting for stable publications",
        )
        self._wait_route(False)
        self._settle(0.3, expected_valid=False)
        # The removal publication above is candidate 1; only this second
        # fresh publication can establish the new accepted snapshot.
        self._publish_graph(reduced)
        self._wait_route(True)

        self._return_active = True
        self._settle(0.3, expected_valid=True)
        log_start = self._log_count()
        self._publish_graph(ROUTE_EDGES)
        self._assert_refresh_log(
            log_start, Log.WARN, True,
            "invalidating active return snapshot and waiting for stable publications",
        )
        self._wait_route(False)
        self._settle(0.3, expected_valid=False)
        self._publish_graph(ROUTE_EDGES)
        self._wait_route(True)

        # Wrong frames remain WARN-level rejections and fail closed. Unlike
        # an edge removal, the rejected marker cannot seed a new candidate.
        log_start = self._log_count()
        self._publish_graph(ROUTE_EDGES, frame="unexpected_map")
        self._wait_for(
            lambda: any(
                log.level == Log.WARN
                and "Rejecting TARE keypose graph outside configured frame map"
                in log.msg
                and "unexpected_map" in log.msg
                for log in self._logs_since(log_start)
            ),
            "wrong-frame graph warning",
        )
        self._wait_route(False)
        self._publish_graph(ROUTE_EDGES)
        self._settle(0.3, expected_valid=False)
        self._publish_graph(ROUTE_EDGES)
        self._wait_route(True)


if __name__ == "__main__":
    rospy.init_node("test_tare_graph_refresh_diagnostics")
    rostest.rosrun(
        "skid_energy_model",
        "tare_graph_refresh_diagnostics",
        TareGraphRefreshDiagnosticsTest,
    )
