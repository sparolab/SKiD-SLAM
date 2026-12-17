#!/usr/bin/env python3

import os
import signal
import threading
import time
import unittest

import rosnode
import rospy
import rostest
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Pose, Twist
from rosgraph_msgs.msg import Clock
from hexplore_rf_sim.msg import (
    SionnaLinkObservation, SionnaObservationStatus)


class SionnaObservationFaultTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rospy.init_node("sionna_observation_fault_test", anonymous=True)
        cls.lock = threading.Lock()
        cls.links = []
        cls.statuses = []
        cls.clock_pub = rospy.Publisher("/clock", Clock, queue_size=2,
                                        latch=True)
        cls.models_pub = rospy.Publisher(
            "/gazebo/model_states", ModelStates, queue_size=2)
        cls.link_sub = rospy.Subscriber(
            "/sionna_observation/links", SionnaLinkObservation,
            cls._link, queue_size=200)
        cls.status_sub = rospy.Subscriber(
            "/sionna_observation/status", SionnaObservationStatus,
            cls._status, queue_size=20)

    @classmethod
    def _link(cls, message):
        with cls.lock:
            cls.links.append(message)

    @classmethod
    def _status(cls, message):
        with cls.lock:
            cls.statuses.append(message)

    @classmethod
    def wait_for(cls, predicate, timeout=20.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with cls.lock:
                if predicate():
                    return
            time.sleep(0.05)
        raise AssertionError("timed out waiting for condition")

    @staticmethod
    def model_states(x_offset=0.0):
        message = ModelStates()
        message.name = ["robot1", "robot2", "robot3"]
        for x, y, z in ((9.0 + x_offset, 17.0, 0.5),
                        (11.0, 17.0, 0.5), (9.0, 19.0, 0.5)):
            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            pose.position.z = z
            pose.orientation.w = 1.0
            message.pose.append(pose)
            message.twist.append(Twist())
        return message

    @classmethod
    def publish_at(cls, seconds, x_offset=0.0, repeats=5):
        clock = Clock()
        clock.clock = rospy.Time.from_sec(seconds)
        models = cls.model_states(x_offset)
        for _ in range(repeats):
            cls.clock_pub.publish(clock)
            cls.models_pub.publish(models)
            time.sleep(0.05)

    @classmethod
    def publish_clock_only(cls, seconds, repeats=5):
        clock = Clock()
        clock.clock = rospy.Time.from_sec(seconds)
        for _ in range(repeats):
            cls.clock_pub.publish(clock)
            time.sleep(0.05)

    def test_pause_reset_and_worker_failure_are_explicit(self):
        # The bridge intentionally creates its Gazebo subscription only after
        # the isolated worker is ready. Seed /clock, wait for that boundary,
        # and only then publish the first physical snapshot.
        self.publish_clock_only(1.0)
        self.wait_for(lambda: self.statuses and self.statuses[-1].worker_ready)
        self.publish_at(1.0)
        self.wait_for(lambda: len(self.links) >= 12)
        self.wait_for(lambda: self.statuses and
                      self.statuses[-1].results_received >= 1)
        with self.lock:
            first_status = self.statuses[-1]
            first_created = int(first_status.snapshots_created)
            first_run = int(first_status.run_id)
            first_result_count = int(first_status.results_received)
        self.assertEqual(first_run, 1)
        self.assertGreaterEqual(first_result_count, 1)

        # A paused simulator may continue publishing ModelStates. Equal source
        # stamps must not create fresh physical snapshots.
        self.publish_at(1.0, repeats=12)
        time.sleep(0.8)
        with self.lock:
            paused_status = self.statuses[-1]
        self.assertEqual(int(paused_status.snapshots_created), first_created)
        self.assertGreater(int(paused_status.repeated_sim_stamp_count), 0)

        self.publish_at(2.0, x_offset=0.5)
        self.wait_for(lambda: self.statuses[-1].results_received >
                      first_result_count)
        with self.lock:
            advanced_snapshot = int(self.statuses[-1].latest_snapshot_id)

        # Backward /clock creates a new run epoch. Results from the old epoch
        # cannot be relabeled as observations from the new simulation run.
        self.publish_at(0.1, x_offset=1.0)
        self.wait_for(lambda: self.statuses[-1].run_id == 2 and
                      self.statuses[-1].latest_snapshot_id > advanced_snapshot)
        with self.lock:
            reset_status = self.statuses[-1]
            run_two_links = [item for item in self.links if item.run_id == 2]
        self.assertEqual(int(reset_status.reset_count), 1)
        self.assertTrue(run_two_links)
        self.assertTrue(all(item.source_stamp.to_sec() == 0.1
                            for item in run_two_links))

        # Terminate only the worker created by this test. The ROS bridge must
        # stay alive and make the wireless layer explicitly unavailable.
        worker_pid = int(reset_status.worker_pid)
        self.assertGreater(worker_pid, 1)
        os.kill(worker_pid, signal.SIGTERM)
        self.wait_for(lambda: self.statuses and
                      not self.statuses[-1].worker_alive and
                      self.statuses[-1].last_status == "WORKER_EXITED")
        self.assertIn("/sionna_observation", rosnode.get_node_names())
        with self.lock:
            results_before = int(self.statuses[-1].results_received)
        self.publish_at(1.0, x_offset=1.5)
        time.sleep(1.0)
        with self.lock:
            final_status = self.statuses[-1]
        self.assertFalse(final_status.worker_alive)
        self.assertFalse(final_status.worker_ready)
        self.assertEqual(int(final_status.results_received), results_before)


if __name__ == "__main__":
    rostest.rosrun("hexplore_rf_sim",
                   "sionna_observation_fault_contract",
                   SionnaObservationFaultTest)
