#!/usr/bin/env python3
"""Local-origin frame contract for energy return, docking, and waypoints."""

import math
import threading
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, Int8
from visualization_msgs.msg import Marker

from hexplore_energy.msg import PathEnergyPrediction
from hexplore_energy.srv import EstimatePathEnergy, SetCharger


NAMESPACE = "/scout_local"
LOCAL_FRAME = "scout_local/map"


class LocalFrameFixture:
    def __init__(self):
        self._lock = threading.Lock()
        self._frame = "map"
        self._graph_enabled = True
        self._shutdown = threading.Event()
        self.odom_publisher = rospy.Publisher(
            NAMESPACE + "/fixture_odometry", Odometry, queue_size=10
        )
        self.graph_publisher = rospy.Publisher(
            NAMESPACE
            + "/sensor_coverage_planner/keypose_graph_edge_marker",
            Marker,
            queue_size=5,
        )
        self.path_publisher = rospy.Publisher(
            NAMESPACE + "/sensor_coverage_planner/global_path_full",
            Path,
            queue_size=5,
        )
        self.waypoint_publisher = rospy.Publisher(
            NAMESPACE + "/way_point_raw", PointStamped, queue_size=5
        )
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def close(self):
        self._shutdown.set()
        self._thread.join(timeout=2.0)

    def set_frame(self, frame):
        with self._lock:
            self._frame = frame

    @staticmethod
    def _point(x, y=0.0, z=0.0):
        return Point(x=x, y=y, z=z)

    def _run(self):
        while not self._shutdown.is_set() and not rospy.is_shutdown():
            with self._lock:
                frame = self._frame
                graph_enabled = self._graph_enabled
            stamp = rospy.Time.now()

            odometry = Odometry()
            odometry.header.stamp = stamp
            odometry.header.frame_id = frame
            odometry.child_frame_id = "scout_local/base_link"
            odometry.pose.pose.position = self._point(2.0)
            odometry.pose.pose.orientation.w = 1.0
            self.odom_publisher.publish(odometry)

            if graph_enabled:
                marker = Marker()
                marker.header.stamp = stamp
                marker.header.frame_id = frame
                marker.ns = "local_frame_fixture"
                marker.id = 0
                marker.type = Marker.LINE_LIST
                marker.action = Marker.ADD
                marker.pose.orientation.w = 1.0
                marker.scale.x = 0.05
                marker.color.a = 1.0
                marker.points = [
                    self._point(2.0),
                    self._point(1.0),
                    self._point(1.0),
                    self._point(0.0),
                ]
                self.graph_publisher.publish(marker)
            time.sleep(0.04)


class EnergyLocalFrameContractTest(unittest.TestCase):
    def setUp(self):
        self._lock = threading.Lock()
        self._latest = {}
        self._counts = {}
        self._subscribers = [
            self._subscribe("charger", PoseStamped, "active_charger_pose"),
            self._subscribe("route", Path, "energy_return_route"),
            self._subscribe("route_valid", Bool, "energy_return_route_valid"),
            self._subscribe("selected", PointStamped, "way_point_selected"),
            self._subscribe(
                "prediction", PathEnergyPrediction, "path_energy_prediction"
            ),
            self._subscribe("stop", Int8, "battery_stop_request"),
        ]
        self._fixture = LocalFrameFixture()

    def tearDown(self):
        self._fixture.close()
        for subscriber in self._subscribers:
            subscriber.unregister()

    def _subscribe(self, key, message_type, relative_topic):
        def callback(message):
            with self._lock:
                self._latest[key] = message
                self._counts[key] = self._counts.get(key, 0) + 1

        return rospy.Subscriber(
            NAMESPACE + "/" + relative_topic,
            message_type,
            callback,
            queue_size=30,
        )

    def _message(self, key):
        with self._lock:
            return self._latest.get(key)

    def _count(self, key):
        with self._lock:
            return self._counts.get(key, 0)

    def _wait_for(self, predicate, timeout=6.0, description="condition"):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if predicate():
                return
            time.sleep(0.02)
        self.fail("timed out waiting for " + description)

    @staticmethod
    def _path(container_frame, pose_frames=None, points=(0.0, 1.0)):
        path = Path()
        path.header.stamp = rospy.Time.now()
        path.header.frame_id = container_frame
        if pose_frames is None:
            pose_frames = [container_frame] * len(points)
        for frame, x in zip(pose_frames, points):
            pose = PoseStamped()
            pose.header = path.header
            pose.header.frame_id = frame
            pose.pose.position.x = x
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        return path

    def test_local_frame_fail_closed_contract(self):
        self._wait_for(
            lambda: self._message("charger") is not None
            and self._message("route") is not None
            and self._message("route_valid") is not None,
            description="latched startup outputs",
        )
        charger = self._message("charger")
        self.assertEqual(charger.header.frame_id, LOCAL_FRAME)
        self.assertEqual(
            (charger.pose.position.x, charger.pose.position.y, charger.pose.position.z),
            (0.0, 0.0, 0.0),
        )
        self.assertEqual(self._message("route").header.frame_id, LOCAL_FRAME)
        self.assertFalse(self._message("route_valid").data)

        # The wrong shared map frame is rejected by both runtime and return
        # planner. The energy node consequently reaches its startup fail-safe.
        self._wait_for(
            lambda: self._message("stop") is not None
            and self._message("stop").data == 2,
            description="wrong-frame odometry fail-closed stop",
        )

        self._fixture.set_frame(LOCAL_FRAME)
        self._wait_for(
            lambda: self._message("stop") is not None
            and self._message("stop").data < 2,
            description="local-frame runtime recovery",
        )
        self._wait_for(
            lambda: self._message("route_valid") is not None
            and self._message("route_valid").data
            and len(self._message("route").poses) >= 2,
            description="connected robot-local graph route",
        )
        route = self._message("route")
        self.assertEqual(route.header.frame_id, LOCAL_FRAME)
        self.assertTrue(
            all(pose.header.frame_id == LOCAL_FRAME for pose in route.poses)
        )
        self.assertTrue(
            all(
                math.isfinite(value)
                for pose in route.poses
                for value in (
                    pose.pose.position.x,
                    pose.pose.position.y,
                    pose.pose.position.z,
                )
            )
        )

        # A namespaced topic does not repair a wrong functional frame.
        selected_before = self._count("selected")
        wrong_waypoint = PointStamped()
        wrong_waypoint.header.stamp = rospy.Time.now()
        wrong_waypoint.header.frame_id = "map"
        wrong_waypoint.point.x = 99.0
        for _ in range(3):
            self._fixture.waypoint_publisher.publish(wrong_waypoint)
            time.sleep(0.03)
        self.assertEqual(self._count("selected"), selected_before)

        local_waypoint = PointStamped()
        local_waypoint.header.stamp = rospy.Time.now()
        local_waypoint.header.frame_id = LOCAL_FRAME
        local_waypoint.point.x = 3.0
        self._fixture.waypoint_publisher.publish(local_waypoint)
        self._wait_for(
            lambda: self._count("selected") > selected_before,
            description="valid local waypoint passthrough",
        )
        selected = self._message("selected")
        self.assertEqual(selected.header.frame_id, LOCAL_FRAME)
        self.assertEqual(selected.point.x, 3.0)

        rospy.wait_for_service(NAMESPACE + "/set_charger", timeout=5.0)
        set_charger = rospy.ServiceProxy(NAMESPACE + "/set_charger", SetCharger)

        def charger_request(frame, charger_id="replacement_home"):
            pose = PoseStamped()
            pose.header.stamp = rospy.Time.now()
            pose.header.frame_id = frame
            pose.pose.orientation.w = 1.0
            return set_charger(
                charger_id, pose, 0.5, 10.0, 0.9, 0.95, 0.8
            )

        self.assertFalse(charger_request("").success)
        self.assertFalse(charger_request("map").success)
        self.assertFalse(charger_request(LOCAL_FRAME, charger_id="").success)
        self.assertTrue(charger_request(LOCAL_FRAME).success)

        rospy.wait_for_service(NAMESPACE + "/estimate_path_energy", timeout=5.0)
        estimate = rospy.ServiceProxy(
            NAMESPACE + "/estimate_path_energy", EstimatePathEnergy
        )
        malformed = self._path(LOCAL_FRAME, [LOCAL_FRAME, "map"])
        malformed_response = estimate(malformed, "", 0.5, 0.5, 0.0, 1.0)
        self.assertFalse(malformed_response.success)
        self.assertFalse(malformed_response.prediction.valid)

        nonfinite = self._path(LOCAL_FRAME)
        nonfinite.poses[1].pose.position.x = float("nan")
        nonfinite_response = estimate(nonfinite, "", 0.5, 0.5, 0.0, 1.0)
        self.assertFalse(nonfinite_response.success)

        valid_path = self._path(LOCAL_FRAME)
        valid_response = estimate(valid_path, "", 0.5, 0.5, 0.0, 1.0)
        self.assertTrue(valid_response.success)
        self.assertTrue(valid_response.prediction.valid)
        self.assertEqual(valid_response.prediction.header.frame_id, LOCAL_FRAME)

        malformed_count = self._count("prediction")
        self._fixture.path_publisher.publish(malformed)
        self._wait_for(
            lambda: self._count("prediction") > malformed_count
            and not self._message("prediction").valid,
            description="malformed active path rejection",
        )
        self.assertEqual(self._message("prediction").header.frame_id, LOCAL_FRAME)

        valid_count = self._count("prediction")
        self._fixture.path_publisher.publish(valid_path)
        self._wait_for(
            lambda: self._count("prediction") > valid_count
            and self._message("prediction").valid,
            description="valid local active path acceptance",
        )
        self.assertEqual(self._message("prediction").header.frame_id, LOCAL_FRAME)

        # A wrong-frame graph received after a valid route invalidates the
        # snapshot immediately, while the empty startup/failure route remains
        # labelled with the configured local frame.
        self._fixture.set_frame("map")
        self._wait_for(
            lambda: self._message("route_valid") is not None
            and not self._message("route_valid").data,
            description="wrong-frame graph invalidation",
        )
        self._wait_for(
            lambda: self._message("route") is not None
            and not self._message("route").poses,
            description="empty invalid route publication",
        )
        self.assertEqual(self._message("route").header.frame_id, LOCAL_FRAME)


if __name__ == "__main__":
    rospy.init_node("energy_local_frame_contract_test")
    rostest.rosrun(
        "hexplore_energy",
        "energy_local_frame_contract",
        EnergyLocalFrameContractTest,
    )
