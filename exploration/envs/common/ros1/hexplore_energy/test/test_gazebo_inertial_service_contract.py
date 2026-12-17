#!/usr/bin/env python3
"""Exercise the actual Gazebo Classic 11 inertial-service naming contract."""

import math
import threading
import time
import unittest

import rospy
import rostest
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import (
    GetLinkProperties,
    GetLinkPropertiesResponse,
    GetLinkState,
    GetLinkStateResponse,
    GetModelProperties,
    GetModelPropertiesResponse,
)
from geometry_msgs.msg import Pose, Twist
from sensor_msgs.msg import JointState

from hexplore_energy.msg import PowerBreakdown
from hexplore_energy.srv import RequestEnergyReturn


class GazeboInertialServiceContractTest(unittest.TestCase):
    def setUp(self):
        self._lock = threading.Lock()
        self._requests = {"model": [], "properties": [], "state": []}
        self._latest_power = None
        self._services = [
            rospy.Service(
                "/gazebo/get_model_properties", GetModelProperties,
                self._get_model_properties),
            rospy.Service(
                "/gazebo/get_link_properties", GetLinkProperties,
                self._get_link_properties),
            rospy.Service(
                "/gazebo/get_link_state", GetLinkState,
                self._get_link_state),
        ]
        self._model_publisher = rospy.Publisher(
            "/gazebo/model_states", ModelStates, queue_size=5)
        self._joint_publisher = rospy.Publisher(
            "/robot1/joint_states", JointState, queue_size=5)
        self._power_subscriber = rospy.Subscriber(
            "/robot1/power_breakdown", PowerBreakdown,
            self._power_callback, queue_size=20)
        self._shutdown = threading.Event()
        self._pump = threading.Thread(target=self._publish_state, daemon=True)
        self._pump.start()

    def tearDown(self):
        self._shutdown.set()
        self._pump.join(timeout=2.0)
        self._power_subscriber.unregister()
        for service in self._services:
            service.shutdown()

    def _get_model_properties(self, request):
        with self._lock:
            self._requests["model"].append(request.model_name)
        response = GetModelPropertiesResponse()
        # This is the Noetic gazebo_ros_api_plugin contract: canonical is
        # empty and body names are unscoped.
        response.canonical_body_name = ""
        response.body_names = ["base_link"]
        response.success = True
        response.status_message = "fake Gazebo Classic 11 response"
        return response

    def _get_link_properties(self, request):
        with self._lock:
            self._requests["properties"].append(request.link_name)
        response = GetLinkPropertiesResponse()
        response.com.orientation.w = 1.0
        response.mass = 52.84
        response.ixx = 4.0
        response.iyy = 5.0
        response.izz = 8.0
        response.success = True
        return response

    def _get_link_state(self, request):
        with self._lock:
            self._requests["state"].append(
                (request.link_name, request.reference_frame))
        response = GetLinkStateResponse()
        response.link_state.link_name = request.link_name
        response.link_state.reference_frame = request.reference_frame
        response.link_state.pose.orientation.w = 1.0
        response.success = True
        return response

    def _power_callback(self, message):
        if message.runtime_mode == "gazebo_dynamics":
            with self._lock:
                self._latest_power = message

    def _publish_state(self):
        names = [
            "front_right_wheel", "front_left_wheel",
            "rear_left_wheel", "rear_right_wheel",
        ]
        while not self._shutdown.is_set() and not rospy.is_shutdown():
            model = ModelStates()
            model.name = ["robot1"]
            model.pose.append(Pose())
            model.twist.append(Twist())
            model.pose[0].orientation.w = 1.0
            model.twist[0].linear.x = 0.5
            self._model_publisher.publish(model)

            joints = JointState()
            joints.header.stamp = rospy.Time.now()
            joints.name = names
            joints.position = [0.0] * 4
            joints.velocity = [3.0, -3.0, -3.0, 3.0]
            joints.effort = [0.0] * 4
            self._joint_publisher.publish(joints)
            time.sleep(0.02)

    def test_empty_canonical_and_unscoped_bodies_resolve(self):
        deadline = time.monotonic() + 15.0
        power = None
        while time.monotonic() < deadline and not rospy.is_shutdown():
            with self._lock:
                power = self._latest_power
                requests = {key: list(value)
                            for key, value in self._requests.items()}
            if power is not None:
                break
            time.sleep(0.02)

        self.assertIsNotNone(power, "gazebo_dynamics never became ready")
        self.assertIn("robot1", requests["model"])
        self.assertIn("robot1::base_link", requests["properties"])
        self.assertIn(
            ("robot1::base_link", "robot1::base_link"), requests["state"])
        self.assertEqual(power.runtime_mode, "gazebo_dynamics")
        self.assertTrue(math.isfinite(power.total_power_w))
        self.assertGreater(power.total_power_w, 5.0)

        rospy.wait_for_service("/robot1/request_energy_return", timeout=3.0)
        response = rospy.ServiceProxy(
            "/robot1/request_energy_return", RequestEnergyReturn)(
                True, "home", "no graph is present")
        self.assertFalse(response.accepted)
        self.assertEqual(response.mission_mode_name, "EXPLORING")


if __name__ == "__main__":
    rospy.init_node("gazebo_inertial_service_contract_test")
    rostest.rosrun(
        "hexplore_energy", "gazebo_inertial_service_contract",
        GazeboInertialServiceContractTest)
