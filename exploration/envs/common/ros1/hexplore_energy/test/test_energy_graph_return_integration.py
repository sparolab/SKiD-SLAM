#!/usr/bin/env python3
"""End-to-end low-SOC return over a nontrivial TARE keypose graph."""

import math
import threading
import time
import unittest

import rospy
import rosgraph
import rosnode
import rostest
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Int8
from visualization_msgs.msg import Marker

from hexplore_energy.msg import EnergyState, PathEnergyPrediction
from hexplore_energy.srv import (
    RequestEnergyReturn,
    SetBatterySoc,
    SetCharger,
)


def polyline_points():
    """Return a folded then 1 m-spaced U-shaped marker topology."""
    # The first three edges travel more than the 1.5 m nominal graph
    # lookahead while folding back within 0.6 m of (10, 0). This models the
    # dense/folded real TARE graph regression where an arc-length carrot can
    # still fall inside AEDE localPlanner's goal-clear radius.
    points = [
        (10.0, 0.0, 0.0),
        (11.0, 0.0, 0.0),
        (10.1, -0.1, 0.0),
    ]
    points.extend((10.0, float(y), 0.0) for y in range(1, 6))
    points.extend((float(x), 5.0, 0.0) for x in range(9, -1, -1))
    points.extend((0.0, float(y), 0.0) for y in range(4, -1, -1))
    return points


class GraphLockPromotionFixture:
    """Planner-only inputs for promoting a pre-return accepted graph."""

    GRAPH_TTL_S = 0.8

    def __init__(self):
        self._lock = threading.Lock()
        self._odometry_enabled = False
        self._return_active = False
        self._graph_publications = 0
        self._last_graph_stamp = rospy.Time()
        self._shutdown = threading.Event()
        prefix = "/lock_promotion"
        self._graph_pub = rospy.Publisher(
            prefix + "/sensor_coverage_planner/keypose_graph_edge_marker",
            Marker,
            queue_size=2,
        )
        self._odom_pub = rospy.Publisher(
            prefix + "/fixture_odometry", Odometry, queue_size=10
        )
        self._charger_pub = rospy.Publisher(
            prefix + "/fixture_charger_pose", PoseStamped, queue_size=10
        )
        self._active_pub = rospy.Publisher(
            prefix + "/energy_return_active", Bool, queue_size=10
        )
        self._publishers = (
            self._graph_pub,
            self._odom_pub,
            self._charger_pub,
            self._active_pub,
        )
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    @staticmethod
    def _point(values):
        return Point(x=values[0], y=values[1], z=values[2])

    def publishers_connected(self):
        return all(
            publisher.get_num_connections() > 0
            for publisher in self._publishers
        )

    def set_odometry_enabled(self, enabled):
        with self._lock:
            self._odometry_enabled = bool(enabled)

    def set_return_active(self, active):
        with self._lock:
            self._return_active = bool(active)

    def graph_publications(self):
        with self._lock:
            return self._graph_publications

    def last_graph_stamp(self):
        with self._lock:
            return self._last_graph_stamp

    def publish_stable_graph(self):
        vertices = polyline_points()
        for _ in range(2):
            marker = Marker()
            marker.header.stamp = rospy.Time.now()
            marker.header.frame_id = "map"
            marker.ns = "keypose_graph"
            marker.id = 0
            marker.type = Marker.LINE_LIST
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.05
            marker.color.a = 1.0
            for start, end in zip(vertices[:-1], vertices[1:]):
                marker.points.append(self._point(start))
                marker.points.append(self._point(end))
            self._graph_pub.publish(marker)
            with self._lock:
                self._graph_publications += 1
                self._last_graph_stamp = marker.header.stamp
            time.sleep(0.06)

    def close(self):
        self._shutdown.set()
        self._thread.join(timeout=2.0)
        for publisher in self._publishers:
            publisher.unregister()

    def _run(self):
        while not self._shutdown.is_set() and not rospy.is_shutdown():
            with self._lock:
                odometry_enabled = self._odometry_enabled
                return_active = self._return_active
            stamp = rospy.Time.now()
            charger = PoseStamped()
            charger.header.stamp = stamp
            charger.header.frame_id = "map"
            charger.pose.orientation.w = 1.0
            self._charger_pub.publish(charger)

            if odometry_enabled:
                odometry = Odometry()
                odometry.header.stamp = stamp
                odometry.header.frame_id = "map"
                odometry.child_frame_id = "lock_promotion/base_link"
                odometry.pose.pose.position = self._point((9.4, 0.5, 0.0))
                odometry.pose.pose.orientation.w = 1.0
                self._odom_pub.publish(odometry)

            self._active_pub.publish(Bool(data=return_active))
            time.sleep(0.02)


class SyntheticTareFixture:
    def __init__(self):
        self._lock = threading.Lock()
        # Start near the middle of the first graph edge, but farther than the
        # integrated local planner's 0.5 m goal-clear radius from either end.
        # Nearest-vertex routing therefore contains a short hairpin and
        # exercises the connector-first return-waypoint regression.
        self._position = (9.4, 0.5, 0.0)
        self._graph_enabled = False
        self._graph_stamp_offset_s = 0.0
        self._graph_publication_budget = None
        self._graph_topology_variant = 0
        self._graph_publications = 0
        self._task_enabled = True
        self._task_publications = 0
        self._odometry_enabled = True
        self._executed_linear_speed_mps = 0.1
        self._executed_yaw_rate_radps = 0.0
        self._charger_enabled = True
        self._shutdown = threading.Event()
        self._odom_pub = rospy.Publisher(
            "/robot1/fixture_odometry", Odometry, queue_size=10
        )
        self._marker_pub = rospy.Publisher(
            "/robot1/sensor_coverage_planner/keypose_graph_edge_marker",
            Marker,
            queue_size=2,
        )
        self._path_pub = rospy.Publisher(
            "/robot1/sensor_coverage_planner/global_path_full",
            Path,
            queue_size=2,
        )
        self._raw_waypoint_pub = rospy.Publisher(
            "/robot1/way_point_raw", PointStamped, queue_size=2
        )
        self._scan_pub = rospy.Publisher(
            "/robot1/registered_scan", PointCloud2, queue_size=2
        )
        self._charger_pub = rospy.Publisher(
            "/robot1/fixture_charger_pose", PoseStamped, queue_size=2
        )
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def configure_graph(
        self,
        enabled,
        stamp_offset_s=0.0,
        publication_budget=None,
        topology_variant=0,
    ):
        with self._lock:
            self._graph_enabled = bool(enabled)
            self._graph_stamp_offset_s = float(stamp_offset_s)
            self._graph_publication_budget = (
                None
                if publication_budget is None
                else max(0, int(publication_budget))
            )
            self._graph_topology_variant = int(topology_variant)
            return self._graph_publications

    def graph_publications(self):
        with self._lock:
            return self._graph_publications

    def set_task_enabled(self, enabled):
        with self._lock:
            self._task_enabled = bool(enabled)
            return self._task_publications

    def task_publications(self):
        with self._lock:
            return self._task_publications

    def set_odometry_enabled(self, enabled):
        with self._lock:
            self._odometry_enabled = bool(enabled)

    def set_charger_enabled(self, enabled):
        with self._lock:
            self._charger_enabled = bool(enabled)

    def set_position(self, position):
        with self._lock:
            self._position = tuple(float(value) for value in position)

    def set_executed_motion(self, linear_speed_mps, yaw_rate_radps=0.0):
        with self._lock:
            self._executed_linear_speed_mps = float(linear_speed_mps)
            self._executed_yaw_rate_radps = float(yaw_rate_radps)

    def close(self):
        self._shutdown.set()
        self._thread.join(timeout=2.0)

    @staticmethod
    def _point(values):
        return Point(x=values[0], y=values[1], z=values[2])

    def _publish_graph(self, stamp, topology_variant):
        vertices = polyline_points()
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = "map"
        marker.ns = "keypose_graph"
        marker.id = 0
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.05
        marker.color.a = 1.0
        for edge_index, (start, end) in enumerate(
            zip(vertices[:-1], vertices[1:])
        ):
            if topology_variant == 2 and edge_index == 10:
                # Remove one edge from the charger-connected component.
                continue
            marker.points.append(self._point(start))
            marker.points.append(self._point(end))
        if topology_variant == 1:
            # A direct start-to-charger shortcut changes the selected route
            # only after that new edge appears in consecutive publications.
            marker.points.append(self._point((10.0, 0.0, 0.0)))
            marker.points.append(self._point((0.0, 0.0, 0.0)))
        self._marker_pub.publish(marker)

        with self._lock:
            self._graph_publications += 1

    def _publish_task(self, stamp):
        path = Path()
        path.header.stamp = stamp
        path.header.frame_id = "map"
        for x in range(10, 41):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = float(x)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self._path_pub.publish(path)
        with self._lock:
            self._task_publications += 1

    def _run(self):
        while not self._shutdown.is_set() and not rospy.is_shutdown():
            with self._lock:
                position = self._position
                graph_enabled = self._graph_enabled
                graph_stamp_offset_s = self._graph_stamp_offset_s
                graph_budget = self._graph_publication_budget
                graph_topology_variant = self._graph_topology_variant
                task_enabled = self._task_enabled
                publish_graph = graph_enabled and (
                    graph_budget is None or graph_budget > 0
                )
                if publish_graph and graph_budget is not None:
                    self._graph_publication_budget -= 1
                odometry_enabled = self._odometry_enabled
                charger_enabled = self._charger_enabled
                executed_linear_speed_mps = self._executed_linear_speed_mps
                executed_yaw_rate_radps = self._executed_yaw_rate_radps
            stamp = rospy.Time.now()
            if task_enabled:
                self._publish_task(stamp)
            if odometry_enabled:
                odometry = Odometry()
                odometry.header.stamp = stamp
                odometry.header.frame_id = "map"
                odometry.child_frame_id = "robot1/base_link"
                odometry.pose.pose.position = self._point(position)
                odometry.pose.pose.orientation.w = 1.0
                odometry.twist.twist.linear.x = executed_linear_speed_mps
                odometry.twist.twist.angular.z = executed_yaw_rate_radps
                self._odom_pub.publish(odometry)

            if charger_enabled:
                charger = PoseStamped()
                charger.header.stamp = stamp
                charger.header.frame_id = "map"
                charger.pose.orientation.w = 1.0
                self._charger_pub.publish(charger)

            raw = PointStamped()
            raw.header.stamp = stamp
            raw.header.frame_id = "map"
            raw.point.x = 30.0
            raw.point.y = -5.0
            self._raw_waypoint_pub.publish(raw)
            scan = PointCloud2()
            scan.header.stamp = stamp
            scan.header.frame_id = "map"
            self._scan_pub.publish(scan)
            if publish_graph:
                graph_stamp = stamp + rospy.Duration.from_sec(
                    graph_stamp_offset_s
                )
                self._publish_graph(graph_stamp, graph_topology_variant)
            time.sleep(0.02)


class EnergyGraphReturnIntegrationTest(unittest.TestCase):
    def setUp(self):
        self._lock = threading.Lock()
        self._latest = {}
        self._modes = []
        self._gated_scan_count = 0
        self._subscribers = [
            self._subscribe("energy", EnergyState, "/robot1/energy_state"),
            self._subscribe("stop", Int8, "/robot1/final_stop"),
            self._subscribe("selected", PointStamped, "/robot1/way_point_selected"),
            self._subscribe("route", Path, "/robot1/energy_return_route"),
            self._subscribe("route_valid", Bool, "/robot1/energy_return_route_valid"),
            self._subscribe("warning", Bool, "/robot1/battery_warning"),
            self._subscribe(
                "suspended", Bool, "/robot1/energy_exploration_suspended"
            ),
            self._subscribe(
                "prediction",
                PathEnergyPrediction,
                "/robot1/path_energy_prediction",
            ),
            self._subscribe(
                "promotion_route",
                Path,
                "/lock_promotion/energy_return_route",
            ),
            self._subscribe(
                "promotion_route_valid",
                Bool,
                "/lock_promotion/energy_return_route_valid",
            ),
            rospy.Subscriber(
                "/robot1/registered_scan_tare",
                PointCloud2,
                self._gated_scan_callback,
                queue_size=50,
            ),
        ]
        self._fixture = SyntheticTareFixture()
        self._promotion_fixture = GraphLockPromotionFixture()
        self._manual_route_pub = rospy.Publisher(
            "/robot1/energy_return_route", Path, queue_size=2
        )
        self._manual_route_valid_pub = rospy.Publisher(
            "/robot1/energy_return_route_valid", Bool, queue_size=2
        )

    def tearDown(self):
        self._promotion_fixture.close()
        self._fixture.close()
        for subscriber in self._subscribers:
            subscriber.unregister()

    def _subscribe(self, key, message_type, topic):
        def callback(message):
            with self._lock:
                self._latest[key] = message
                if key == "energy":
                    self._modes.append(message.mission_mode_name)

        return rospy.Subscriber(topic, message_type, callback, queue_size=50)

    def _message(self, key):
        with self._lock:
            return self._latest.get(key)

    def _gated_scan_callback(self, _message):
        with self._lock:
            self._gated_scan_count += 1

    def _scan_count(self):
        with self._lock:
            return self._gated_scan_count

    def _mode_history(self):
        with self._lock:
            return list(self._modes)

    def _exercise_unlocked_graph_promotion(self):
        fixture = self._promotion_fixture
        self._wait_for(
            lambda: fixture.publishers_connected()
            and self._message("promotion_route_valid") is not None,
            "planner-only lock-promotion fixture connections",
        )
        self.assertFalse(self._message("promotion_route_valid").data)

        # Accept a stable graph during ordinary exploration while odometry is
        # absent. The charger source stamp and its receipt continue to refresh.
        fixture.publish_stable_graph()
        publication_count = fixture.graph_publications()
        self.assertEqual(publication_count, 2)
        time.sleep(0.12)

        # The return rising edge cannot lock without fresh odometry. No energy
        # node exists in this namespace, so this transition is fixture-owned.
        fixture.set_return_active(True)
        time.sleep(0.18)
        self.assertFalse(self._message("promotion_route_valid").data)
        self.assertEqual(fixture.graph_publications(), publication_count)

        graph_age = (rospy.Time.now() - fixture.last_graph_stamp()).to_sec()
        self.assertGreaterEqual(graph_age, 0.0)
        self.assertLess(graph_age, fixture.GRAPH_TTL_S)

        # Restore odometry while the accepted graph's source and receipt ages
        # are still inside the graph TTL. BuildRoute must promote that graph to
        # a locked snapshot without any subsequent graph publication.
        fixture.set_odometry_enabled(True)
        self._wait_for(
            lambda: self._message("promotion_route_valid") is not None
            and self._message("promotion_route_valid").data
            and self._message("promotion_route") is not None
            and len(self._message("promotion_route").poses) >= 3,
            "BuildRoute promotion after fresh odometry recovery",
        )
        promoted_route = self._message("promotion_route")
        self.assertGreater(self._route_length(promoted_route), 19.5)
        self.assertEqual(fixture.graph_publications(), publication_count)

        # Once promoted, the route must survive past both graph source and
        # receipt TTLs while odometry and charger messages remain fresh.
        remaining = (
            fixture.GRAPH_TTL_S
            + 0.25
            - (rospy.Time.now() - fixture.last_graph_stamp()).to_sec()
        )
        if remaining > 0.0:
            time.sleep(remaining)
        self.assertGreater(
            (rospy.Time.now() - fixture.last_graph_stamp()).to_sec(),
            fixture.GRAPH_TTL_S,
        )
        self.assertEqual(fixture.graph_publications(), publication_count)
        self.assertTrue(self._message("promotion_route_valid").data)
        self.assertGreaterEqual(len(self._message("promotion_route").poses), 3)

    def _wait_for(self, predicate, description, timeout=10.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            try:
                if predicate():
                    return
            except (AttributeError, IndexError, TypeError):
                pass
            time.sleep(0.02)
        self.fail(f"timed out waiting for {description}")

    @staticmethod
    def _route_length(path):
        return sum(
            math.dist(
                (
                    before.pose.position.x,
                    before.pose.position.y,
                    before.pose.position.z,
                ),
                (
                    after.pose.position.x,
                    after.pose.position.y,
                    after.pose.position.z,
                ),
            )
            for before, after in zip(path.poses[:-1], path.poses[1:])
        )

    def test_low_soc_uses_graph_route_charges_and_resumes(self):
        self._wait_for(
            lambda: self._message("energy") is not None
            and self._message("energy").mission_mode_name == "EXPLORING"
            and self._message("selected") is not None
            and self._scan_count() >= 3,
            "initial exploration and raw TARE waypoint passthrough",
        )
        raw_selected = self._message("selected")
        self.assertAlmostEqual(raw_selected.point.x, 30.0, delta=1.0e-6)
        self.assertAlmostEqual(raw_selected.point.y, -5.0, delta=1.0e-6)
        self._exercise_unlocked_graph_promotion()
        master = rosgraph.Master(rospy.get_name())
        retained_node_uris = {
            name: rosnode.get_api_uri(master, name, skip_cache=True)
            for name in (
                rospy.get_name(),
                "/robot1/tare_graph_return_planner",
                "/robot1/tare_exploration_input_gate",
            )
        }
        self.assertTrue(all(retained_node_uris.values()))

        # Charger updates are atomic across the physical integrator and mission
        # manager. A target below critical_recovery_soc must not partially
        # replace the active charger. Taper >= target explicitly disables taper.
        rospy.wait_for_service("/robot1/set_charger", timeout=5.0)
        set_charger = rospy.ServiceProxy("/robot1/set_charger", SetCharger)
        initial_charger_id = self._message("energy").active_charger_id
        charger_pose = PoseStamped()
        charger_pose.header.stamp = rospy.Time.now()
        charger_pose.header.frame_id = "map"
        charger_pose.pose.orientation.w = 1.0
        rejected = set_charger(
            "must_not_commit", charger_pose, 1.0, 10.0, 0.9, 0.05, 0.05
        )
        self.assertFalse(rejected.success)
        self.assertEqual(rejected.active_charger_id, initial_charger_id)
        accepted = set_charger(
            "atomic_test_charger", charger_pose, 1.0, 10.0, 0.9, 0.80, 1.0
        )
        self.assertTrue(accepted.success)
        self.assertEqual(accepted.active_charger_id, "atomic_test_charger")

        # Lower SOC only after proving ordinary exploration passthrough. The
        # warning requests RETURNING immediately, but missing-route motion has
        # a bounded grace period and graph-building scans remain enabled.
        rospy.wait_for_service("/robot1/set_battery_soc", timeout=5.0)
        set_soc = rospy.ServiceProxy(
            "/robot1/set_battery_soc", SetBatterySoc
        )
        response = set_soc(0.40)
        self.assertTrue(response.success)
        self._wait_for(
            lambda: self._message("warning") is not None
            and self._message("warning").data
            and self._message("energy").mission_mode_name
            == "RETURNING_TO_CHARGER"
            and self._message("stop") is not None
            and self._message("stop").data == 0
            and self._message("suspended") is not None
            and not self._message("suspended").data
            and "RETURN_ROUTE_ACQUISITION_PENDING"
            in self._message("prediction").status_message,
            "warning-triggered bounded route acquisition grace",
        )
        initial_soc = self._message("energy").soc
        grace_scan_count = self._scan_count()
        self._wait_for(
            lambda: self._message("stop").data == 2
            and not self._message("suspended").data
            and "RETURN_ROUTE_ACQUISITION_TIMEOUT_HOLD"
            in self._message("prediction").status_message
            and self._scan_count() > grace_scan_count + 3,
            "fail-closed acquisition timeout with scan-gate recovery",
        )

        # Receipt time alone cannot make delayed or future-dated source data
        # safe. Drive both failure modes for several publications before
        # allowing a current graph into the planner.
        publication_count = self._fixture.configure_graph(True, -1.0)
        self._wait_for(
            lambda: self._fixture.graph_publications()
            >= publication_count + 5,
            "stale graph fixture publications",
        )
        time.sleep(0.15)
        self.assertIsNotNone(self._message("route_valid"))
        self.assertFalse(self._message("route_valid").data)

        publication_count = self._fixture.configure_graph(True, 1.0)
        self._wait_for(
            lambda: self._fixture.graph_publications()
            >= publication_count + 5,
            "future graph fixture publications",
        )
        time.sleep(0.15)
        self.assertFalse(self._message("route_valid").data)

        # One marker cannot replace the route graph because TARE publishes the
        # visualization before later maintenance. TARE also grows its graph in
        # normal operation, so a newer marker may add geometry: only edges
        # common to two fresh publications are accepted. The new shortcut
        # below is excluded on its first appearance, while the stable long
        # route component becomes usable. This is still not a collision
        # certificate.
        publication_count = self._fixture.configure_graph(
            True, 0.0, publication_budget=1
        )
        self._wait_for(
            lambda: self._fixture.graph_publications()
            >= publication_count + 1,
            "first current graph candidate",
        )
        time.sleep(0.15)
        self.assertFalse(self._message("route_valid").data)
        publication_count = self._fixture.configure_graph(
            True, 0.0, publication_budget=1, topology_variant=1
        )
        self._wait_for(
            lambda: self._fixture.graph_publications()
            >= publication_count + 1,
            "changed second graph candidate with stable route edges",
        )
        self._wait_for(
            lambda: self._message("route_valid") is not None
            and self._message("route_valid").data
            and self._message("route") is not None
            and len(self._message("route").poses) >= 3,
            "connected TARE keypose graph route",
        )
        route = self._message("route")
        self.assertGreater(self._route_length(route), 19.5)
        self.assertTrue(any(p.pose.position.y > 4.5 for p in route.poses))

        # A stable candidate received while odometry is stale must not
        # partially replace and unlock the previous snapshot. Age the graph
        # beyond its TTL, restore only odometry, and require the old long route
        # to recover and remain locked without another graph publication.
        self._fixture.set_odometry_enabled(False)
        self._fixture.configure_graph(False)
        self._wait_for(
            lambda: self._message("route_valid") is not None
            and not self._message("route_valid").data,
            "route hold after odometry becomes stale",
        )
        publication_count = self._fixture.configure_graph(
            True, 0.0, publication_budget=1, topology_variant=1
        )
        self._wait_for(
            lambda: self._fixture.graph_publications()
            >= publication_count + 1,
            "stable shortcut candidate with stale odometry",
        )
        self._fixture.configure_graph(False)
        time.sleep(0.35)
        self._fixture.set_odometry_enabled(True)
        self._wait_for(
            lambda: self._message("route_valid") is not None
            and self._message("route_valid").data
            and self._message("route") is not None
            and self._route_length(self._message("route")) > 19.5,
            "atomic recovery of the previous locked graph snapshot",
        )
        time.sleep(0.35)
        self.assertTrue(self._message("route_valid").data)
        self.assertGreater(self._route_length(self._message("route")), 19.5)

        # With fresh odometry, the next repeated shortcut publication can now
        # atomically replace the snapshot and shorten the Dijkstra route.
        publication_count = self._fixture.configure_graph(
            True, 0.0, publication_budget=1, topology_variant=1
        )
        self._wait_for(
            lambda: self._fixture.graph_publications()
            >= publication_count + 1,
            "fresh repeated shortcut edge",
        )
        self._wait_for(
            lambda: self._message("route_valid") is not None
            and self._message("route_valid").data
            and self._message("route") is not None
            and self._route_length(self._message("route")) < 12.0,
            "shortcut admitted only after a repeated fresh edge",
        )

        # Additions cannot enter the accepted snapshot until repeated, while
        # removal of any accepted edge fails closed immediately. Two complete
        # base publications then re-establish the full connected route.
        publication_count = self._fixture.configure_graph(
            True, 0.0, publication_budget=1, topology_variant=2
        )
        self._wait_for(
            lambda: self._fixture.graph_publications()
            >= publication_count + 1,
            "accepted graph-edge removal",
        )
        self._wait_for(
            lambda: self._message("route_valid") is not None
            and not self._message("route_valid").data,
            "fail-closed route after accepted edge removal",
        )
        publication_count = self._fixture.configure_graph(
            True, 0.0, publication_budget=2, topology_variant=0
        )
        self._wait_for(
            lambda: self._fixture.graph_publications()
            >= publication_count + 2,
            "two fresh base graph publications after removal",
        )
        self._wait_for(
            lambda: self._message("route_valid") is not None
            and self._message("route_valid").data,
            "connected route recovery after edge removal",
        )

        # No return-request service is called: warning SOC already entered the
        # controlled RETURNING state before the route became available.
        self._wait_for(
            lambda: self._message("energy").mission_mode_name
            == "RETURNING_TO_CHARGER"
            and self._message("energy").return_required
            and not self._message("prediction").return_feasible
            and self._message("suspended") is not None
            and self._message("suspended").data,
            "automatic pre-recharge decision",
        )

        # A graph timestamp that moves backwards within the age TTL models a
        # producer reset/reordered epoch rather than ordinary staleness. It
        # must invalidate even a locked snapshot. A subsequent current graph
        # must then be able to replace and re-lock it during RETURNING.
        publication_count = self._fixture.configure_graph(True, -0.20)
        self._wait_for(
            lambda: self._fixture.graph_publications()
            >= publication_count + 2,
            "regressed graph fixture publications",
        )
        self._wait_for(
            lambda: self._message("route_valid") is not None
            and not self._message("route_valid").data,
            "fail-closed route after graph stamp regression",
        )
        self._wait_for(
            lambda: self._message("stop") is not None
            and self._message("stop").data == 2
            and self._message("suspended") is not None
            and not self._message("suspended").data,
            "route-loss hold and graph-reacquisition scan gate",
        )
        self._fixture.configure_graph(True, 0.0)
        self._wait_for(
            lambda: self._message("route_valid") is not None
            and self._message("route_valid").data
            and self._message("stop").data == 0
            and self._message("suspended").data,
            "fresh graph replacement during return",
        )

        # Return suspension closes TARE's registered-scan gate, so no new
        # graph should be required after the fresh rising-edge snapshot. Let
        # the graph age well beyond its test TTL and require the route to stay
        # valid. Odometry and charger receipt TTLs deliberately remain live.
        self._fixture.configure_graph(False)
        time.sleep(0.50)
        self.assertTrue(self._message("route_valid").data)

        self._fixture.set_odometry_enabled(False)
        self._wait_for(
            lambda: self._message("route_valid") is not None
            and not self._message("route_valid").data
            and self._message("stop").data == 2
            and not self._message("suspended").data,
            "fail-closed route after odometry TTL",
        )
        self._fixture.set_odometry_enabled(True)
        self._wait_for(
            lambda: self._message("route_valid") is not None
            and self._message("route_valid").data
            and self._message("stop").data == 0
            and self._message("suspended").data,
            "route recovery from fresh odometry using locked graph",
        )

        self._fixture.set_charger_enabled(False)
        self._wait_for(
            lambda: self._message("route_valid") is not None
            and not self._message("route_valid").data
            and self._message("stop").data == 2
            and not self._message("suspended").data,
            "fail-closed route after charger TTL",
        )
        self._fixture.set_charger_enabled(True)
        self._wait_for(
            lambda: self._message("route_valid") is not None
            and self._message("route_valid").data
            and self._message("stop").data == 0
            and self._message("suspended").data,
            "route recovery from fresh charger pose using locked graph",
        )

        self.assertEqual(self._message("stop").data, 0)
        frozen_scan_count = self._scan_count()
        time.sleep(0.20)
        self.assertLessEqual(self._scan_count(), frozen_scan_count + 1)
        self._wait_for(
            lambda: self._message("selected") is not None
            and self._message("selected").point.x > 9.9
            and abs(self._message("selected").point.y) < 0.1,
            "connector-first graph lookahead waypoint selection",
        )
        return_waypoint = self._message("selected").point
        self.assertAlmostEqual(return_waypoint.x, 10.0, delta=0.1)
        self.assertAlmostEqual(return_waypoint.y, 0.0, delta=0.1)
        self.assertGreater(
            math.dist(
                (return_waypoint.x, return_waypoint.y),
                (9.4, 0.5),
            ),
            0.6,
        )

        # Moving closer to an adjacent graph vertex before reaching the
        # transaction's connector must not replace that connector. Re-selecting
        # the instantaneous nearest vertex can make a real robot chase nearby
        # branches indefinitely on a dense or folded TARE keypose graph.
        connector_stamp = self._message("selected").header.stamp
        self._fixture.set_position((9.39, 1.0, 0.0))
        self._wait_for(
            lambda: self._message("selected") is not None
            and self._message("selected").header.stamp > connector_stamp,
            "new return waypoint sample after moving near an adjacent vertex",
        )
        locked_connector = self._message("selected").point
        self.assertAlmostEqual(locked_connector.x, 10.0, delta=0.1)
        self.assertAlmostEqual(locked_connector.y, 0.0, delta=0.1)

        self._fixture.set_position((10.0, 0.0, 0.0))
        self._wait_for(
            lambda: self._message("selected") is not None
            and self._message("selected").point.x > 9.9
            and self._message("selected").point.y > 0.9,
            "spatially clear lookahead after reaching the graph connector",
        )
        graph_waypoint = self._message("selected").point
        self.assertAlmostEqual(graph_waypoint.x, 10.0, delta=0.1)
        self.assertAlmostEqual(graph_waypoint.y, 1.0, delta=0.2)
        self.assertGreater(
            math.dist(
                (graph_waypoint.x, graph_waypoint.y),
                (10.0, 0.0),
            ),
            0.6,
        )

        # Stop task publication while still returning, leaving a valid framed
        # pre-charge path cached throughout docking and charging.
        self._fixture.set_task_enabled(False)
        time.sleep(0.10)
        task_count_before_resume = self._fixture.task_publications()
        for position in polyline_points()[1:]:
            self._fixture.set_position(position)
            time.sleep(0.06)

        self._wait_for(
            lambda: "DOCKING" in self._mode_history()
            and self._message("stop").data == 2,
            "full stop at the charger",
        )
        # The stop command alone is not proof of a physical stop. The fixture
        # is still reporting 0.1 m/s, so charging must remain disabled.
        time.sleep(0.20)
        self.assertEqual(
            self._message("energy").mission_mode_name,
            "DOCKING",
        )
        self.assertFalse(self._message("energy").charging)
        self._fixture.set_executed_motion(0.0)
        time.sleep(0.20)
        self.assertEqual(
            self._message("energy").mission_mode_name,
            "DOCKING",
        )
        self._wait_for(
            lambda: self._message("energy").mission_mode_name == "CHARGING"
            and self._message("energy").charging,
            "physical charge integration",
        )
        # Any renewed executed motion must disable physical charging and force
        # a stop-protected DOCKING state until the full dwell is satisfied again.
        self._fixture.set_executed_motion(0.1)
        self._wait_for(
            lambda: self._message("energy").mission_mode_name == "DOCKING"
            and not self._message("energy").charging
            and self._message("stop").data == 2,
            "motion during charging returns to docking",
        )
        self._fixture.set_executed_motion(0.0)
        self._wait_for(
            lambda: self._message("energy").mission_mode_name == "CHARGING"
            and self._message("energy").charging,
            "charging resumes only after a second settled dwell",
        )
        # The retained pre-charge path must not be enough to release the resume
        # stop after target SOC is reached.
        resume_scan_count = self._scan_count()
        self._wait_for(
            lambda: self._message("energy").mission_mode_name
            == "RESUMING_EXPLORATION"
            and self._message("stop").data == 2
            and self._message("suspended") is not None
            and not self._message("suspended").data
            and "RESUME_PLAN_PENDING_HOLD"
            in self._message("prediction").status_message
            and self._scan_count() > resume_scan_count + 3,
            "post-charge stop hold with only the registered-scan gate open",
            timeout=15.0,
        )
        time.sleep(0.15)
        self.assertEqual(
            self._message("energy").mission_mode_name,
            "RESUMING_EXPLORATION",
        )
        self.assertEqual(self._message("stop").data, 2)
        self.assertEqual(
            self._fixture.task_publications(), task_count_before_resume
        )

        # The same retained TARE/map pipeline now publishes one or more paths
        # after the recorded resume transition. Only that fresh callback may
        # move the mission back to EXPLORING and release the physical stop.
        post_resume_baseline = self._fixture.set_task_enabled(True)
        self._wait_for(
            lambda: self._fixture.task_publications() > post_resume_baseline
            and self._message("energy").mission_mode_name == "EXPLORING"
            and self._message("stop").data == 0,
            "fresh post-resume global path and stop release",
        )
        final_state = self._message("energy")
        self.assertGreater(final_state.soc, initial_soc)
        self.assertAlmostEqual(final_state.soc, 0.80, delta=0.01)
        self.assertTrue(final_state.map_state_preserved)
        for name, original_uri in retained_node_uris.items():
            self.assertEqual(
                rosnode.get_api_uri(master, name, skip_cache=True),
                original_uri,
                f"retained TARE/map pipeline node restarted: {name}",
            )
        self._wait_for(
            lambda: self._scan_count() > frozen_scan_count + 3,
            "registered-scan forwarding after exploration resume",
        )
        for mode in (
            "RETURNING_TO_CHARGER",
            "DOCKING",
            "CHARGING",
            "RESUMING_EXPLORATION",
            "EXPLORING",
        ):
            self.assertIn(mode, self._mode_history())

        # A SetCharger transaction must invalidate a cached route before the
        # service responds. Stop the planner so no asynchronous replacement
        # can mask this exact old-route race, then prove that a newly received
        # framed route restores explicit-return admission.
        killed, failed = rosnode.kill_nodes(
            ["/robot1/tare_graph_return_planner"]
        )
        self.assertIn("/robot1/tare_graph_return_planner", killed)
        self.assertEqual(failed, [])
        rospy.wait_for_service("/robot1/request_energy_return", timeout=5.0)
        request_return = rospy.ServiceProxy(
            "/robot1/request_energy_return", RequestEnergyReturn
        )
        fresh_route = Path()
        fresh_route.header.stamp = rospy.Time.now()
        fresh_route.header.frame_id = "map"
        for x in (10.0, 0.0):
            pose = PoseStamped()
            pose.header = fresh_route.header
            pose.pose.position.x = x
            pose.pose.orientation.w = 1.0
            fresh_route.poses.append(pose)
        for _ in range(3):
            self._manual_route_pub.publish(fresh_route)
            self._manual_route_valid_pub.publish(Bool(data=True))
            time.sleep(0.03)
        cached_route_response = request_return(
            True, "atomic_test_charger", "cached-route precondition"
        )
        self.assertTrue(cached_route_response.accepted)

        replacement = set_charger(
            "replacement_charger", charger_pose, 1.0, 10.0, 0.9, 0.80, 1.0
        )
        self.assertTrue(replacement.success)
        stale_route_response = request_return(
            True, "replacement_charger", "must not reuse old charger route"
        )
        self.assertFalse(stale_route_response.accepted)

        for _ in range(3):
            self._manual_route_pub.publish(fresh_route)
            self._manual_route_valid_pub.publish(Bool(data=True))
            time.sleep(0.03)
        fresh_route_response = request_return(
            True, "replacement_charger", "fresh replacement route"
        )
        self.assertTrue(fresh_route_response.accepted)


if __name__ == "__main__":
    rospy.init_node("test_energy_graph_return_integration", anonymous=True)
    rostest.rosrun(
        "hexplore_energy",
        "energy_graph_return_integration",
        EnergyGraphReturnIntegrationTest,
    )
