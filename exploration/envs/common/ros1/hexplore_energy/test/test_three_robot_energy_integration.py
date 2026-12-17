#!/usr/bin/env python3
"""Deterministic ROS integration test for three independent energy systems."""

import threading
import time
import unittest

import rospy
import rosgraph
import rosnode
import rostest
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Int8

from hexplore_energy.msg import EnergyState, PowerBreakdown
from hexplore_energy.srv import (
    AcknowledgeTaskRelay,
    EnableCharging,
    RequestEnergyReturn,
    SetBatterySoc,
    SetExplorationAssignment,
)


ROBOT_NAMES = ("robot1", "robot2", "robot3")


class ExecutedOdometryPump:
    """Publishes finite executed odometry without depending on cmd_vel."""

    def __init__(self):
        self._lock = threading.Lock()
        self._positions = {
            "robot1": (2.0, 0.0, 0.0),
            "robot2": (5.0, 0.0, 0.0),
            "robot3": (8.0, 0.0, 0.0),
        }
        self._enabled = {name: True for name in ROBOT_NAMES}
        self._path_enabled = False
        self._path_publications = 0
        self._publishers = {
            name: rospy.Publisher(
                f"/{name}/state_estimation", Odometry, queue_size=5
            )
            for name in ROBOT_NAMES
        }
        # A deterministic stand-in for the separately tested graph planner.
        # Keeping a valid framed route present lets this test focus on
        # namespace, docking freshness, charging, and robot independence.
        self._route_publisher = rospy.Publisher(
            "/robot1/energy_return_route", Path, queue_size=2, latch=True
        )
        self._route_valid_publisher = rospy.Publisher(
            "/robot1/energy_return_route_valid", Bool,
            queue_size=2, latch=True
        )
        self._path_publisher = rospy.Publisher(
            "/robot1/sensor_coverage_planner/global_path_full",
            Path,
            queue_size=2,
        )
        self._shutdown = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def set_position(self, robot_name, x, y=0.0, z=0.0):
        with self._lock:
            self._positions[robot_name] = (float(x), float(y), float(z))

    def set_enabled(self, robot_name, enabled):
        with self._lock:
            self._enabled[robot_name] = bool(enabled)

    def set_path_enabled(self, enabled):
        with self._lock:
            self._path_enabled = bool(enabled)
            return self._path_publications

    def path_publications(self):
        with self._lock:
            return self._path_publications

    def close(self):
        self._shutdown.set()
        self._thread.join(timeout=2.0)

    def _run(self):
        while not self._shutdown.is_set() and not rospy.is_shutdown():
            with self._lock:
                positions = dict(self._positions)
                enabled = dict(self._enabled)
                path_enabled = self._path_enabled
            stamp = rospy.Time.now()
            for name in ROBOT_NAMES:
                if not enabled[name]:
                    continue
                message = Odometry()
                message.header.stamp = stamp
                message.header.frame_id = "map"
                message.child_frame_id = f"{name}/base_link"
                message.pose.pose.position.x = positions[name][0]
                message.pose.pose.position.y = positions[name][1]
                message.pose.pose.position.z = positions[name][2]
                message.pose.pose.orientation.w = 1.0
                # Zero twist is an actual stopped executed state. The AEDE
                # provider may finite-difference pose, but never uses cmd_vel.
                self._publishers[name].publish(message)
            route = Path()
            route.header.stamp = stamp
            route.header.frame_id = "map"
            for x in (2.0, 0.0):
                pose = PoseStamped()
                pose.header = route.header
                pose.pose.position.x = x
                pose.pose.orientation.w = 1.0
                route.poses.append(pose)
            self._route_publisher.publish(route)
            self._route_valid_publisher.publish(Bool(data=True))
            if path_enabled:
                path = Path()
                path.header.stamp = stamp
                path.header.frame_id = "map"
                for x in (0.0, 0.1):
                    pose = PoseStamped()
                    pose.header = path.header
                    pose.pose.position.x = x
                    pose.pose.orientation.w = 1.0
                    path.poses.append(pose)
                self._path_publisher.publish(path)
                with self._lock:
                    self._path_publications += 1
            time.sleep(0.02)


class ThreeRobotEnergyIntegrationTest(unittest.TestCase):
    def setUp(self):
        self._lock = threading.Lock()
        self._latest = {name: {} for name in ROBOT_NAMES}
        self._history = {
            name: {"energy": [], "stop": []} for name in ROBOT_NAMES
        }
        self._subscribers = []
        for name in ROBOT_NAMES:
            self._subscribe(name, "battery", BatteryState, "battery_state")
            self._subscribe(name, "energy", EnergyState, "energy_state")
            self._subscribe(name, "stop", Int8, "final_stop")
            self._subscribe(name, "power", PowerBreakdown, "power_breakdown")
        self._odometry = ExecutedOdometryPump()

    def tearDown(self):
        self._odometry.close()
        for subscriber in self._subscribers:
            subscriber.unregister()

    def _subscribe(self, robot_name, key, message_type, topic_suffix):
        def callback(message, name=robot_name, message_key=key):
            with self._lock:
                self._latest[name][message_key] = message
                if message_key == "energy":
                    self._history[name]["energy"].append(message)
                if message_key == "stop":
                    self._history[name]["stop"].append(message.data)

        self._subscribers.append(
            rospy.Subscriber(
                f"/{robot_name}/{topic_suffix}",
                message_type,
                callback,
                queue_size=50,
            )
        )

    def _message(self, robot_name, key):
        with self._lock:
            return self._latest[robot_name].get(key)

    def _energy_modes(self, robot_name):
        with self._lock:
            return [message.mission_mode_name for message in self._history[robot_name]["energy"]]

    def _energy_messages(self, robot_name):
        with self._lock:
            return list(self._history[robot_name]["energy"])

    def _wait_for(self, predicate, description, timeout=10.0):
        deadline = time.monotonic() + timeout
        last_error = None
        while time.monotonic() < deadline and not rospy.is_shutdown():
            try:
                if predicate():
                    return
            except (AttributeError, KeyError, TypeError) as error:
                last_error = error
            time.sleep(0.02)
        detail = f"; last transient error: {last_error}" if last_error else ""
        self.fail(f"timed out waiting for {description}{detail}")

    @staticmethod
    def _service(name, service_type):
        rospy.wait_for_service(name, timeout=10.0)
        return rospy.ServiceProxy(name, service_type)

    def test_three_robot_namespaces_charge_resume_and_critical_stop(self):
        self.assertFalse(
            rospy.get_param("/use_sim_time", False),
            "rostest intentionally uses wall time; dt=0 pause is a core gtest invariant",
        )
        self._wait_for(
            lambda: all(
                self._message(name, "battery") is not None
                and self._message(name, "energy") is not None
                and self._message(name, "stop") is not None
                and self._message(name, "stop").data == 0
                and self._message(name, "power") is not None
                and self._message(name, "power").runtime_mode == "aede_kinematic"
                for name in ROBOT_NAMES
            ),
            "all three aede_kinematic energy systems",
        )
        master = rosgraph.Master(rospy.get_name())
        retained_node_uris = {
            name: rosnode.get_api_uri(master, name, skip_cache=True)
            for name in (rospy.get_name(), "/robot1/energy_system")
        }
        self.assertTrue(all(retained_node_uris.values()))

        published_topics = {name for name, _ in rospy.get_published_topics()}
        for name in ROBOT_NAMES:
            self.assertIn(f"/{name}/battery_state", published_topics)
            self.assertIn(f"/{name}/energy_state", published_topics)
            self.assertIn(f"/{name}/final_stop", published_topics)
            self.assertEqual(self._message(name, "battery").location, name)
            self.assertEqual(self._message(name, "energy").robot_id, name)
            self.assertEqual(self._message(name, "energy").mission_mode_name, "EXPLORING")
            self.assertEqual(self._message(name, "stop").data, 0)
        self.assertNotIn("/battery_state", published_topics)
        self.assertNotIn("/energy_state", published_topics)
        self.assertNotIn("/final_stop", published_topics)

        initial_soc = {
            name: self._message(name, "energy").soc for name in ROBOT_NAMES
        }
        self.assertAlmostEqual(initial_soc["robot1"], 0.40, delta=0.01)
        self.assertAlmostEqual(initial_soc["robot2"], 0.70, delta=0.01)
        self.assertAlmostEqual(initial_soc["robot3"], 0.90, delta=0.01)

        # A fleet process owns generation numbers and writes each robot only
        # through that robot's namespaced service. Same-generation exact
        # replays are idempotent; the energy node performs no allocation.
        assignments = {
            "robot1": (
                10,
                ["robot1-cell-a", "robot1-cell-b"],
                ["robot1-view-a", "robot1-view-b"],
                ["robot1-task-a", "robot1-task-b"],
            ),
            "robot2": (
                20,
                ["robot2-cell-a"],
                ["robot2-view-a"],
                ["robot2-task-a"],
            ),
            "robot3": (
                30,
                ["robot3-cell-a"],
                ["robot3-view-a"],
                ["robot3-task-a"],
            ),
        }
        set_assignment = {}
        for name, payload in assignments.items():
            set_assignment[name] = self._service(
                f"/{name}/set_exploration_assignment",
                SetExplorationAssignment,
            )
            assignment_response = set_assignment[name](*payload)
            self.assertTrue(assignment_response.accepted)
            self.assertTrue(assignment_response.changed)

        replay = set_assignment["robot1"](
            10,
            ["robot1-cell-b", "robot1-cell-a"],
            ["robot1-view-b", "robot1-view-a"],
            ["robot1-task-b", "robot1-task-a"],
        )
        self.assertTrue(replay.accepted)
        self.assertFalse(replay.changed)
        self._wait_for(
            lambda: all(
                self._message(name, "energy").assignment_initialized
                and self._message(name, "energy").assignment_generation
                == assignments[name][0]
                for name in ROBOT_NAMES
            ),
            "all three namespaced assignment snapshots",
        )

        acknowledge_relay = self._service(
            "/robot1/acknowledge_task_relay", AcknowledgeTaskRelay
        )
        outside_repair = acknowledge_relay(
            10,
            "robot2",
            ["robot1-cell-a"],
            [],
            [],
        )
        self.assertFalse(outside_repair.accepted)
        self.assertEqual(outside_repair.resulting_assignment_generation, 10)

        # With wall time, the exact dt=0 simulation-clock invariant remains in
        # test_battery_model. Here one executed-state stream becomes stale:
        # non-locomotion energy remains deterministic and only that robot must
        # enter its bounded fail-closed stop.
        self._odometry.set_enabled("robot2", False)
        self._wait_for(
            lambda: self._message("robot2", "stop").data == 2,
            "robot2 stale-runtime full stop",
        )
        self.assertAlmostEqual(
            self._message("robot2", "energy").soc,
            initial_soc["robot2"],
            delta=1.0e-6,
        )
        self.assertEqual(self._message("robot1", "stop").data, 0)
        self.assertEqual(self._message("robot3", "stop").data, 0)
        self._odometry.set_enabled("robot2", True)
        self._wait_for(
            lambda: self._message("robot2", "stop").data == 0,
            "robot2 fresh-runtime stop release",
        )

        enable_charging = self._service(
            "/robot1/enable_charging", EnableCharging
        )
        enable_response = enable_charging(True, "home")
        self.assertTrue(enable_response.success)
        self.assertTrue(enable_response.charging_enabled)

        # A geometrically docked but stale executed pose must not authorize
        # DOCKING/CHARGING. Fresh odometry is restored after the return state
        # is observable.
        self._odometry.set_position("robot1", 0.0)
        self._odometry.set_enabled("robot1", False)
        time.sleep(0.25)
        request_return = self._service(
            "/robot1/request_energy_return", RequestEnergyReturn
        )
        response = request_return(True, "home", "three-robot rostest")
        self.assertTrue(response.accepted)
        self._wait_for(
            lambda: self._message("robot1", "energy").mission_mode_name
            == "RETURNING_TO_CHARGER",
            "robot1 return mode",
        )
        # Seed a valid pre-charge global path while already returning. It stays
        # cached through docking/charging and is the stale path that must not
        # release the post-charge resume barrier.
        path_baseline = self._odometry.set_path_enabled(True)
        self._wait_for(
            lambda: self._odometry.path_publications() > path_baseline + 3,
            "pre-charge framed global path fixture",
        )
        self._wait_for(
            lambda: self._message("robot1", "stop").data == 2,
            "robot1 stale-runtime hold while returning",
        )
        self.assertFalse(
            self._message("robot1", "energy").accept_new_exploration_targets
        )
        self.assertTrue(self._message("robot1", "energy").release_unfinished_tasks)
        self.assertTrue(self._message("robot1", "energy").request_plan_repair)
        self.assertEqual(self._message("robot1", "energy").assignment_generation, 10)
        self.assertEqual(
            self._message("robot1", "energy").unfinished_task_ids,
            ["robot1-task-a", "robot1-task-b"],
        )
        self.assertEqual(self._message("robot2", "stop").data, 0)
        self.assertEqual(self._message("robot3", "stop").data, 0)

        # The central allocator first writes a complete newer target snapshot.
        # Only then does it acknowledge the exact source subset. The source
        # service does not call or mutate either peer namespace.
        target_update = set_assignment["robot2"](
            21,
            ["robot1-cell-a", "robot2-cell-a"],
            ["robot1-view-a", "robot2-view-a"],
            ["robot1-task-a", "robot2-task-a"],
        )
        self.assertTrue(target_update.accepted)
        self.assertTrue(target_update.changed)
        self._wait_for(
            lambda: self._message("robot2", "energy").assignment_generation
            == 21,
            "allocator-written robot2 assignment generation",
        )
        robot2_before_source_ack = (
            self._message("robot2", "energy").assignment_generation,
            list(self._message("robot2", "energy").unfinished_cell_ids),
            list(self._message("robot2", "energy").unfinished_viewpoint_ids),
            list(self._message("robot2", "energy").unfinished_task_ids),
        )
        robot3_before_source_ack = (
            self._message("robot3", "energy").assignment_generation,
            list(self._message("robot3", "energy").unfinished_cell_ids),
            list(self._message("robot3", "energy").unfinished_viewpoint_ids),
            list(self._message("robot3", "energy").unfinished_task_ids),
        )
        relay_response = acknowledge_relay(
            10,
            "robot2",
            ["robot1-cell-a"],
            ["robot1-view-a"],
            ["robot1-task-a"],
        )
        self.assertTrue(relay_response.accepted)
        self.assertEqual(relay_response.resulting_assignment_generation, 11)
        self.assertEqual(relay_response.remaining_cell_ids, ["robot1-cell-b"])
        self.assertEqual(
            relay_response.remaining_viewpoint_ids, ["robot1-view-b"]
        )
        self.assertEqual(relay_response.remaining_task_ids, ["robot1-task-b"])
        self._wait_for(
            lambda: self._message("robot1", "energy").assignment_generation
            == 11
            and self._message("robot1", "energy").last_relay_ack_valid,
            "robot1 relay acknowledgement audit state",
        )
        robot1_energy = self._message("robot1", "energy")
        self.assertEqual(robot1_energy.last_relay_target_robot_id, "robot2")
        self.assertEqual(robot1_energy.last_relay_source_generation, 10)
        self.assertEqual(robot1_energy.last_relay_resulting_generation, 11)
        self.assertEqual(robot1_energy.last_relay_cell_ids, ["robot1-cell-a"])
        self.assertEqual(
            robot1_energy.last_relay_viewpoint_ids, ["robot1-view-a"]
        )
        self.assertEqual(robot1_energy.last_relay_task_ids, ["robot1-task-a"])
        time.sleep(0.10)
        self.assertEqual(
            (
                self._message("robot2", "energy").assignment_generation,
                list(self._message("robot2", "energy").unfinished_cell_ids),
                list(
                    self._message("robot2", "energy").unfinished_viewpoint_ids
                ),
                list(self._message("robot2", "energy").unfinished_task_ids),
            ),
            robot2_before_source_ack,
        )
        self.assertEqual(
            (
                self._message("robot3", "energy").assignment_generation,
                list(self._message("robot3", "energy").unfinished_cell_ids),
                list(
                    self._message("robot3", "energy").unfinished_viewpoint_ids
                ),
                list(self._message("robot3", "energy").unfinished_task_ids),
            ),
            robot3_before_source_ack,
        )
        time.sleep(0.10)
        self.assertEqual(
            self._message("robot1", "energy").mission_mode_name,
            "RETURNING_TO_CHARGER",
        )
        self.assertEqual(self._message("robot1", "stop").data, 2)
        # Stop paths well before docking so the last valid pre-charge path is
        # cached, with no callback queued near the target-SOC transition.
        self._odometry.set_path_enabled(False)
        time.sleep(0.10)
        stale_path_publications = self._odometry.path_publications()
        self._odometry.set_position("robot1", 2.0)
        self._odometry.set_enabled("robot1", True)
        self._wait_for(
            lambda: self._message("robot1", "stop").data == 0,
            "robot1 fresh-runtime return release",
        )
        self._odometry.set_position("robot1", 0.0)

        # Synthetic executed odometry reaches the assigned charger. The full
        # stop must be observed before physical charging begins.
        self._wait_for(
            lambda: "DOCKING" in self._energy_modes("robot1"),
            "observable robot1 docking transition",
        )
        # The state machine can enter CHARGING only after its final_stop
        # subscriber has observed level 2; the following assertion therefore
        # verifies the arbiter stop causally without racing a 25 ms transient.
        self._wait_for(
            lambda: any(
                message.mission_mode_name == "CHARGING" and message.charging
                for message in self._energy_messages("robot1")
            ),
            "physical robot1 charging",
        )
        charging_soc = next(
            message.soc
            for message in self._energy_messages("robot1")
            if message.mission_mode_name == "CHARGING" and message.charging
        )
        self._wait_for(
            lambda: any(
                message.soc > charging_soc + 0.02
                for message in self._energy_messages("robot1")
            ),
            "integrated SOC increase while charging",
        )
        self._wait_for(
            lambda: self._message("robot1", "energy").mission_mode_name
            == "RESUMING_EXPLORATION"
            and self._message("robot1", "stop").data == 2,
            "target SOC and post-charge replan hold",
            timeout=15.0,
        )
        time.sleep(0.15)
        self.assertEqual(
            self._message("robot1", "energy").mission_mode_name,
            "RESUMING_EXPLORATION",
        )
        self.assertEqual(self._message("robot1", "stop").data, 2)
        self.assertEqual(
            self._odometry.path_publications(), stale_path_publications
        )

        post_resume_baseline = self._odometry.set_path_enabled(True)
        self._wait_for(
            lambda: self._odometry.path_publications() > post_resume_baseline
            and self._message("robot1", "energy").mission_mode_name
            == "EXPLORING"
            and self._message("robot1", "stop").data == 0,
            "fresh post-resume global path and physical stop release",
        )

        modes = self._energy_modes("robot1")
        for required_mode in (
            "RETURNING_TO_CHARGER",
            "DOCKING",
            "CHARGING",
            "RESUMING_EXPLORATION",
            "EXPLORING",
        ):
            self.assertIn(required_mode, modes)
        self.assertAlmostEqual(
            self._message("robot1", "energy").soc, 0.60, delta=0.01
        )
        self.assertTrue(self._message("robot1", "energy").map_state_preserved)
        for name, original_uri in retained_node_uris.items():
            self.assertEqual(
                rosnode.get_api_uri(master, name, skip_cache=True),
                original_uri,
                f"retained map/energy node restarted: {name}",
            )

        # Charging/stopping robot1 must not mutate either unaffected robot.
        for name in ("robot2", "robot3"):
            self.assertEqual(self._message(name, "energy").mission_mode_name, "EXPLORING")
            self.assertEqual(self._message(name, "stop").data, 0)
            self.assertAlmostEqual(
                self._message(name, "energy").soc,
                initial_soc[name],
                delta=1.0e-6,
            )

        # Empty SOC produces cutoff/critical state and a namespaced full stop.
        disable_response = enable_charging(False, "home")
        self.assertTrue(disable_response.success)
        self.assertFalse(disable_response.charging_enabled)
        set_soc = self._service("/robot1/set_battery_soc", SetBatterySoc)
        set_response = set_soc(0.0)
        self.assertTrue(set_response.success)
        self._wait_for(
            lambda: self._message("robot1", "energy").mission_mode_name
            == "CRITICAL_STOP"
            and self._message("robot1", "energy").critical
            and self._message("robot1", "stop").data == 2,
            "critical SOC namespaced full stop",
        )
        for name in ("robot2", "robot3"):
            self.assertEqual(self._message(name, "stop").data, 0)
            self.assertEqual(self._message(name, "energy").mission_mode_name, "EXPLORING")

        # This per-robot energy process is deliberately not required by
        # roslaunch. Its death must stop only robot2 via the arbiter's stale
        # heartbeat policy while both peer energy nodes keep publishing.
        peer_stamps = {
            name: self._message(name, "energy").header.stamp.to_sec()
            for name in ("robot1", "robot3")
        }
        killed, failed = rosnode.kill_nodes(["/robot2/energy_system"])
        self.assertIn("/robot2/energy_system", killed)
        self.assertEqual(failed, [])
        self._wait_for(
            lambda: self._message("robot2", "stop").data == 2,
            "robot2 fail-closed stop after energy process death",
        )
        self._wait_for(
            lambda: all(
                self._message(name, "energy").header.stamp.to_sec()
                > peer_stamps[name]
                for name in ("robot1", "robot3")
            ),
            "unaffected robot energy heartbeats after robot2 process death",
        )
        self.assertEqual(self._message("robot3", "stop").data, 0)
        self.assertEqual(
            self._message("robot3", "energy").mission_mode_name,
            "EXPLORING",
        )


if __name__ == "__main__":
    rospy.init_node("test_three_robot_energy_integration", anonymous=True)
    rostest.rosrun(
        "hexplore_energy",
        "energy_three_robot_integration",
        ThreeRobotEnergyIntegrationTest,
    )
