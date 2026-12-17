#!/usr/bin/env python3

import math
import threading
import unittest

import rospy
import sensor_msgs.point_cloud2 as point_cloud2
import tf2_ros
from geometry_msgs.msg import PointStamped, PoseStamped, Quaternion
from nav_msgs.msg import Odometry, Path
from hexplore_merge.msg import PoseReferenceStatus
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from tf.transformations import quaternion_from_euler
from visualization_msgs.msg import Marker, MarkerArray


ROBOTS = {
    "robot1": (11.0, -4.0, 1.2, 0.35),
    "robot2": (-8.0, 9.0, 0.6, -1.1),
    "robot3": (24.0, -13.0, 2.0, 2.2),
}
SENSOR_Z = 0.4877


class PoseReferenceAdapterTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rospy.init_node("pose_reference_adapter_three_robot_test")
        cls.lock = threading.Lock()
        cls.odometry = {}
        cls.clouds = {}
        cls.statuses = {}
        cls.auxiliary = {}
        cls.odom_publishers = {}
        cls.cloud_publishers = {}
        cls.subscribers = []
        for robot in ROBOTS:
            cls.odom_publishers[robot] = rospy.Publisher(
                "/pose_test/{}/odom_in".format(robot),
                Odometry,
                queue_size=5,
            )
            cls.cloud_publishers[robot] = rospy.Publisher(
                "/pose_test/{}/cloud_in".format(robot),
                PointCloud2,
                queue_size=5,
            )
            cls.subscribers.append(rospy.Subscriber(
                "/pose_test/{}/odom_out".format(robot),
                Odometry,
                lambda message, name=robot: cls._store(
                    cls.odometry, name, message),
                queue_size=5,
            ))
            cls.subscribers.append(rospy.Subscriber(
                "/pose_test/{}/cloud_out".format(robot),
                PointCloud2,
                lambda message, name=robot: cls._store(
                    cls.clouds, name, message),
                queue_size=5,
            ))
            cls.subscribers.append(rospy.Subscriber(
                "/pose_test/{}/status".format(robot),
                PoseReferenceStatus,
                lambda message, name=robot: cls._store(
                    cls.statuses, name, message),
                queue_size=5,
            ))
        cls.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        cls.tf_listener = tf2_ros.TransformListener(cls.tf_buffer)
        cls.relay_path_publisher = rospy.Publisher(
            "/pose_test/relay/path_in", Path, queue_size=2)
        cls.relay_point_publisher = rospy.Publisher(
            "/pose_test/relay/point_in", PointStamped, queue_size=2)
        for topic, message_type, key in (
                ("/pose_test/relay/path_out", Path, "relay_path"),
                ("/pose_test/relay/point_out", PointStamped, "relay_point")):
            cls.subscribers.append(rospy.Subscriber(
                topic,
                message_type,
                lambda message, name=key: cls._store(
                    cls.auxiliary, name, message),
                queue_size=3,
            ))

    @classmethod
    def _store(cls, collection, robot, message):
        with cls.lock:
            collection[robot] = message

    @staticmethod
    def _odom(robot, stamp):
        x, y, z, yaw = ROBOTS[robot]
        quaternion = quaternion_from_euler(0.0, 0.0, yaw)
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = "map"
        message.child_frame_id = "sensor"
        # The tracked sensor is SENSOR_Z above base_link. With yaw-only spawn
        # attitude its world z offset is unchanged.
        message.pose.pose.position.x = x
        message.pose.pose.position.y = y
        message.pose.pose.position.z = z + SENSOR_Z
        message.pose.pose.orientation = Quaternion(*quaternion)
        return message

    @staticmethod
    def _wait_for(predicate, timeout=12.0):
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        rate = rospy.Rate(50)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            if predicate():
                return
            rate.sleep()
        raise AssertionError("timed out waiting for ROS contract")

    def test_three_independent_local_origins(self):
        self._wait_for(lambda: all(
            publisher.get_num_connections() > 0
            for publisher in list(self.odom_publishers.values())
            + list(self.cloud_publishers.values())))

        first_stamp = rospy.Time.now()
        second_stamp = first_stamp + rospy.Duration(0.2)
        third_stamp = first_stamp + rospy.Duration(0.4)
        for robot in ROBOTS:
            self.odom_publishers[robot].publish(
                self._odom(robot, first_stamp))
        rospy.sleep(0.1)
        for robot in ROBOTS:
            self.odom_publishers[robot].publish(
                self._odom(robot, second_stamp))
        rospy.sleep(0.1)
        for robot in ROBOTS:
            self.odom_publishers[robot].publish(
                self._odom(robot, third_stamp))

        self._wait_for(lambda: all(
            robot in self.odometry
            and robot in self.statuses
            and self.statuses[robot].origin_initialized
            for robot in ROBOTS))

        for robot in ROBOTS:
            with self.lock:
                odometry = self.odometry[robot]
                status = self.statuses[robot]
            self.assertEqual(odometry.header.frame_id, robot + "/map")
            self.assertEqual(odometry.child_frame_id, robot + "/velodyne")
            self.assertAlmostEqual(odometry.pose.pose.position.x, 0.0, places=7)
            self.assertAlmostEqual(odometry.pose.pose.position.y, 0.0, places=7)
            self.assertAlmostEqual(
                odometry.pose.pose.position.z, SENSOR_Z, places=7)
            self.assertAlmostEqual(odometry.pose.pose.orientation.z, 0.0,
                                   places=7)
            self.assertAlmostEqual(abs(odometry.pose.pose.orientation.w), 1.0,
                                   places=7)
            self.assertEqual(status.header.frame_id, robot + "/map")
            self.assertEqual(status.robot_id, robot)
            self.assertEqual(status.pose_reference_mode, "local_origin")
            self.assertEqual(status.local_map_frame, robot + "/map")
            self.assertFalse(status.global_pose_available)
            self.assertTrue(status.origin_initialized)
            self.assertEqual(status.origin_epoch, 1)
            self.assertGreater(status.origin_source_stamp.to_nsec(), 0)
            self.assertEqual(status.initialization_failure_reason, "")

            transform = self.tf_buffer.lookup_transform(
                robot + "/map", robot + "/base_link", rospy.Time(0),
                rospy.Duration(2.0))
            self.assertAlmostEqual(transform.transform.translation.x, 0.0,
                                   places=7)
            self.assertAlmostEqual(transform.transform.translation.y, 0.0,
                                   places=7)
            self.assertAlmostEqual(transform.transform.translation.z, 0.0,
                                   places=7)
            self.assertAlmostEqual(transform.transform.rotation.z, 0.0,
                                   places=7)
            self.assertAlmostEqual(abs(transform.transform.rotation.w), 1.0,
                                   places=7)

        # Publish a point at each source sensor origin. It must land at the
        # same local sensor pose as Odometry, proving the cloud and odometry
        # use one latched rigid transform.
        cloud_stamp = third_stamp + rospy.Duration(0.1)
        for robot, (x, y, z, _) in ROBOTS.items():
            header = Header(stamp=cloud_stamp, frame_id="map")
            cloud = point_cloud2.create_cloud_xyz32(
                header, [(x, y, z + SENSOR_Z)])
            self.cloud_publishers[robot].publish(cloud)
        self._wait_for(lambda: all(robot in self.clouds for robot in ROBOTS))
        for robot in ROBOTS:
            with self.lock:
                cloud = self.clouds[robot]
            self.assertEqual(cloud.header.frame_id, robot + "/map")
            point = next(point_cloud2.read_points(
                cloud, field_names=("x", "y", "z"), skip_nans=False))
            self.assertAlmostEqual(point[0], 0.0, places=5)
            self.assertAlmostEqual(point[1], 0.0, places=5)
            self.assertAlmostEqual(point[2], SENSOR_Z, places=5)

        frames = {self.odometry[robot].header.frame_id for robot in ROBOTS}
        self.assertEqual(len(frames), 3)
        self.assertFalse(self.tf_buffer.can_transform(
            "robot1/map", "robot2/map", rospy.Time(0),
            rospy.Duration(0.1)))
        self.assertFalse(self.tf_buffer.can_transform(
            "robot1/map", "robot3/map", rospy.Time(0),
            rospy.Duration(0.1)))

        # Exercise the heterogeneous YAML relay.
        self._wait_for(lambda: all(
            publisher.get_num_connections() > 0
            for publisher in (
                self.relay_path_publisher,
                self.relay_point_publisher,
            )))
        path_stamp = rospy.Time.now()
        relay_path = Path(header=Header(stamp=path_stamp, frame_id="map"))
        relay_path.poses = [PoseStamped(), PoseStamped()]
        relay_path.poses[0].pose.position.x = 1.0
        relay_path.poses[1].header.frame_id = "map"
        relay_path.poses[1].pose.position.y = 2.0
        self.relay_path_publisher.publish(relay_path)
        relay_point = PointStamped(
            header=Header(stamp=path_stamp, frame_id="map"))
        relay_point.point.x = 3.0
        self.relay_point_publisher.publish(relay_point)


        required_auxiliary = {"relay_path", "relay_point"}
        self._wait_for(lambda: required_auxiliary.issubset(
            set(self.auxiliary)))
        with self.lock:
            relayed_path = self.auxiliary["relay_path"]
            relayed_point = self.auxiliary["relay_point"]
        self.assertEqual(relayed_path.header.frame_id, "robot1/map")
        self.assertTrue(all(
            pose.header.frame_id == "robot1/map"
            and pose.header.stamp == relayed_path.header.stamp
            for pose in relayed_path.poses))
        self.assertEqual(relayed_point.header.frame_id, "robot1/map")


if __name__ == "__main__":
    import rostest
    rostest.rosrun(
        "hexplore_server_bringup",
        "pose_reference_adapter_three_robot",
        PoseReferenceAdapterTest,
    )
