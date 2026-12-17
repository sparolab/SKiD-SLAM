#!/usr/bin/env python3
"""Exercise the ground and aerial GT odometry chains on an isolated ROS master."""
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
import xmlrpc.client

import numpy as np
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[3]


def main():
    out = Path(tempfile.mkdtemp(prefix='hexplore_gt_odom_'))
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    os.environ.update(ROS_MASTER_URI='http://127.0.0.1:%d' % port,
                      ROS_HOSTNAME='127.0.0.1', ROS_LOG_DIR=str(out / 'ros_logs'))
    os.environ.pop('ROS_IP', None)
    children, streams = [], []

    def spawn(command, name):
        stream = (out / (name + '.log')).open('w')
        streams.append(stream)
        children.append(subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT,
                                         start_new_session=True))

    def wait_for(predicate, timeout=12):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(.02)
        raise AssertionError('timed out; logs: ' + str(out))

    try:
        spawn(['roscore', '-p', str(port)], 'master')
        rpc = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
        def master_ready():
            try:
                return rpc.getPid('/gt_odom_test')[0] == 1
            except OSError:
                return False
        wait_for(master_ready)
        import rospy
        import yaml
        from gazebo_msgs.msg import ModelStates
        from geometry_msgs.msg import Pose, Twist, Vector3Stamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import PointCloud2, PointField
        from sensor_msgs import point_cloud2
        from std_msgs.msg import Header, String

        rospy.init_node('gt_odom_test', disable_signals=True)
        fields = [PointField(name, offset, PointField.FLOAT32, 1)
                  for name, offset in (('x', 0), ('y', 4), ('z', 8), ('intensity', 12))]
        ground = '/ground'
        aerial = '/drone'
        streams_out = {name: [] for name in ('ground_raw', 'ground_gravity', 'ground_aligned', 'ground_status',
                                             'aerial_raw', 'aerial_gravity', 'aerial_aligned', 'aerial_status',
                                             'aerial_body')}
        subscribers = []
        for name, topic, kind in (
            ('ground_raw', ground + '/fastlio/odometry', Odometry),
            ('ground_gravity', ground + '/fastlio/gravity', Vector3Stamped),
            ('ground_aligned', ground + '/fastlio/gravity_aligned/odometry', Odometry),
            ('ground_status', ground + '/fastlio_gravity_adapter/status', String),
            ('aerial_raw', aerial + '/fastlio/odometry', Odometry),
            ('aerial_gravity', aerial + '/fastlio/gravity', Vector3Stamped),
            ('aerial_aligned', aerial + '/fastlio/gravity_aligned/odometry', Odometry),
            ('aerial_status', aerial + '/fastlio_gravity_adapter/status', String),
            ('aerial_body', aerial + '/aerial/body_odometry', Odometry)):
            subscribers.append(rospy.Subscriber(topic, kind, streams_out[name].append, queue_size=50))

        def configure(node, params):
            for key, value in params.items():
                rospy.set_param(node + '/' + key, value)

        ground_offset = np.array([.4, -.2, .6])
        air_offset = np.array([0., 0., -.2])
        configure(ground + '/fastlio/gt_odom_bridge', dict(
            model_name='ground', cloud_topic=ground + '/fastlio/points',
            odometry_topic=ground + '/fastlio/odometry', gravity_topic=ground + '/fastlio/gravity',
            lidar_x_offset=float(ground_offset[0]), lidar_y_offset=float(ground_offset[1]), lidar_z_offset=float(ground_offset[2]),
            maximum_model_state_age_s=.4))
        configure(ground + '/fastlio/plio_dense_cloud', dict(
            cloud_topic=ground + '/fastlio/points', odometry_topic=ground + '/fastlio/odometry',
            output_topic=ground + '/fastlio/cloud_registered'))
        configure(aerial + '/fastlio/aerial_gt_odom_bridge', dict(
            robot='drone', cloud_topic=aerial + '/fastlio/points',
            gt_odometry_topic=aerial + '/aerial/ground_truth/body_odometry',
            odometry_topic=aerial + '/fastlio/odometry', gravity_topic=aerial + '/fastlio/gravity',
            lidar_x_offset=0., lidar_y_offset=0., lidar_z_offset=float(air_offset[2]),
            maximum_pose_gap=.3, maximum_source_age=2.))
        configure(aerial + '/fastlio/aerial_sensor_bridge', dict(
            robot='drone', cloud_topic=aerial + '/fastlio/points',
            odometry_topic=aerial + '/fastlio/odometry', output_cloud_topic=aerial + '/fastlio/cloud_registered',
            publish_imu_gravity=False))
        configure(aerial + '/aerial_navigation', yaml.safe_load(
            (ROOT / 'src/hexplore_aerial_navigation/config/aerial.yaml').read_text()))
        configure(aerial + '/aerial_navigation', dict(
            map_frame='drone/map', use_gt_odometry_twist=True, use_upper_lidar=False))
        for robot in (ground, aerial):
            configure(robot + '/fastlio_gravity_adapter', dict(
                robot_id=robot[1:], session_id=robot[1:] + '_fixture',
                input_odometry_is_gt=True, input_gravity_is_gt=True,
                input_odometry_topic=robot + '/fastlio/odometry',
                input_gravity_topic=robot + '/fastlio/gravity',
                input_cloud_topic=robot + '/fastlio/cloud_registered',
                output_odometry_topic=robot + '/fastlio/gravity_aligned/odometry',
                output_cloud_topic=robot + '/fastlio/gravity_aligned/cloud_registered',
                maximum_source_age_s=2., maximum_receipt_age_s=2.))

        lib = ROOT / 'devel/lib/hexplore_server_bringup'
        spawn([str(lib / 'gt_odom_bridge.py'), '__ns:=/ground/fastlio', '__name:=gt_odom_bridge'], 'ground_gt')
        spawn([str(lib / 'plio_dense_cloud.py'), '__ns:=/ground/fastlio', '__name:=plio_dense_cloud'], 'ground_cloud')
        spawn([str(lib / 'aerial_gt_odom_bridge'), '__ns:=/drone/fastlio', '__name:=aerial_gt_odom_bridge'], 'aerial_gt')
        spawn([str(lib / 'aerial_sensor_bridge'), '__ns:=/drone/fastlio', '__name:=aerial_sensor_bridge'], 'aerial_cloud')
        spawn([str(ROOT / 'devel/lib/hexplore_aerial_navigation/aerial_navigation_node'),
               '__ns:=/drone', '__name:=aerial_navigation'], 'aerial_navigation')
        for robot in (ground, aerial):
            spawn([str(lib / 'fastlio_gravity_adapter'), '__ns:=' + robot, '__name:=fastlio_gravity_adapter'],
                  robot[1:] + '_gravity_adapter')

        states = rospy.Publisher('/gazebo/model_states', ModelStates, queue_size=10)
        ground_cloud = rospy.Publisher(ground + '/fastlio/points', PointCloud2, queue_size=10)
        air_cloud = rospy.Publisher(aerial + '/fastlio/points', PointCloud2, queue_size=10)
        air_gt = rospy.Publisher(aerial + '/aerial/ground_truth/body_odometry', Odometry, queue_size=10)
        air_origin = rospy.Publisher(aerial + '/aerial/origin', Header, queue_size=1, latch=True)
        air_state = rospy.Publisher(aerial + '/state_estimation', Odometry, queue_size=20)
        wait_for(lambda: states.get_num_connections() and ground_cloud.get_num_connections() >= 2 and
                 air_gt.get_num_connections() and air_cloud.get_num_connections() >= 2 and
                 air_origin.get_num_connections() and air_state.get_num_connections())

        def vector(value):
            return np.array([value.x, value.y, value.z])

        def pose(position, rotation):
            result = Pose()
            result.position.x, result.position.y, result.position.z = position
            q = rotation.as_quat()
            result.orientation.x, result.orientation.y, result.orientation.z, result.orientation.w = q
            return result

        def twist(linear, angular):
            result = Twist()
            result.linear.x, result.linear.y, result.linear.z = linear
            result.angular.x, result.angular.y, result.angular.z = angular
            return result

        def cloud(stamp, frame):
            return point_cloud2.create_cloud(Header(stamp=stamp, frame_id=frame), fields, [(1., 0., 0., 5.)])

        def check_vectors(actual, expected):
            assert np.allclose(vector(actual), expected, atol=1e-6), (vector(actual), expected)

        def check_rotation(actual, expected):
            got = Rotation.from_quat([actual.x, actual.y, actual.z, actual.w])
            assert np.linalg.norm((got.inv() * expected).as_rotvec()) < 1e-6

        def stamped(items, stamp):
            return next((value for value in items if value.header.stamp == stamp), None)

        initial_rotation = Rotation.from_euler('xyz', [.2, -.15, .3])
        initial_position = np.array([2., -1., .5])
        linear = np.array([1.2, -.2, .3])
        angular = np.array([.1, .2, 1.])
        state = ModelStates(name=['ground'], pose=[pose(initial_position, initial_rotation)],
                            twist=[twist(linear, angular)])
        first_stamp = None
        # ROS publisher registration can precede the downstream TCPROS
        # handshake. Repeat a stationary ground sample until the complete
        # raw-odometry/cloud/gravity triple is observed.
        for _ in range(40):
            states.publish(state)
            time.sleep(.08)
            candidate_stamp = rospy.Time.now()
            ground_cloud.publish(cloud(candidate_stamp, 'ground/velodyne'))
            time.sleep(.12)
            if (stamped(streams_out['ground_aligned'], candidate_stamp) is not None and
                    stamped(streams_out['ground_gravity'], candidate_stamp) is not None):
                first_stamp = candidate_stamp
                break
        if first_stamp is None:
            print('ground streams:', {key: len(values) for key, values in streams_out.items()}, flush=True)
            print('ground adapter:', [message.data for message in streams_out['ground_status'][-2:]], flush=True)
            raise AssertionError('no ground GT triple; logs: ' + str(out))
        first_raw = stamped(streams_out['ground_raw'], first_stamp)
        first_aligned = stamped(streams_out['ground_aligned'], first_stamp)
        check_vectors(first_raw.pose.pose.position, np.zeros(3))
        check_rotation(first_raw.pose.pose.orientation, Rotation.from_quat([0., 0., 0., 1.]))
        expected_gravity = initial_rotation.inv().apply([0., 0., -9.81])
        check_vectors(stamped(streams_out['ground_gravity'], first_stamp).vector, expected_gravity)
        expected_v = initial_rotation.inv().apply(linear + np.cross(angular, initial_rotation.apply(ground_offset)))
        check_vectors(first_raw.twist.twist.linear, expected_v)
        check_vectors(first_raw.twist.twist.angular, initial_rotation.inv().apply(angular))
        check_vectors(first_aligned.twist.twist.linear, expected_v)

        second_rotation = Rotation.from_euler('xyz', [.1, -.05, .5])
        second_position = initial_position + [.4, -.3, .2]
        state.pose[0] = pose(second_position, second_rotation)
        states.publish(state)
        time.sleep(.08)
        second_stamp = rospy.Time.now()
        ground_cloud.publish(cloud(second_stamp, 'ground/velodyne'))
        wait_for(lambda: stamped(streams_out['ground_aligned'], second_stamp) is not None)
        raw = stamped(streams_out['ground_raw'], second_stamp)
        aligned = stamped(streams_out['ground_aligned'], second_stamp)
        initial_sensor = initial_position + initial_rotation.apply(ground_offset)
        expected_position = initial_rotation.inv().apply(second_position + second_rotation.apply(ground_offset) - initial_sensor)
        check_vectors(raw.pose.pose.position, expected_position)
        check_rotation(raw.pose.pose.orientation, initial_rotation.inv() * second_rotation)
        basis = Rotation.from_quat([first_aligned.pose.pose.orientation.x, first_aligned.pose.pose.orientation.y,
                                    first_aligned.pose.pose.orientation.z, first_aligned.pose.pose.orientation.w])
        check_vectors(aligned.pose.pose.position, basis.apply(expected_position))
        check_rotation(aligned.pose.pose.orientation, basis * initial_rotation.inv() * second_rotation)

        # ModelStates is unstamped. A received state that has gone stale must
        # never be relabelled with a fresh scan timestamp as current GT.
        time.sleep(.5)
        stale_stamp = rospy.Time.now()
        ground_cloud.publish(cloud(stale_stamp, 'ground/velodyne'))
        time.sleep(.2)
        assert stamped(streams_out['ground_raw'], stale_stamp) is None

        air_rotation = Rotation.from_euler('xyz', [-.1, .2, -.3])
        air_linear = np.array([.4, .5, -.1])
        air_angular = np.array([.2, -.1, .3])
        end_time = rospy.Time.now() - rospy.Duration(.05)
        start_time = end_time - rospy.Duration(.1)
        scan_time = start_time + rospy.Duration(.05)
        for stamp, position in ((start_time, [1., 2., 3.]), (end_time, [1.2, 2.4, 3.2])):
            gt = Odometry(header=Header(stamp=stamp, frame_id='world'), child_frame_id='drone_body')
            gt.pose.pose = pose(position, air_rotation)
            gt.twist.twist = twist(air_linear, air_angular)
            air_gt.publish(gt)
        time.sleep(.1)
        air_cloud.publish(cloud(scan_time, 'drone/velodyne'))
        wait_for(lambda: stamped(streams_out['aerial_aligned'], scan_time) is not None and
                 stamped(streams_out['aerial_gravity'], scan_time) is not None)
        raw = stamped(streams_out['aerial_raw'], scan_time)
        check_vectors(raw.pose.pose.position, np.zeros(3))
        check_rotation(raw.pose.pose.orientation, Rotation.from_quat([0., 0., 0., 1.]))
        expected_v = air_rotation.inv().apply(air_linear + np.cross(air_angular, air_rotation.apply(air_offset)))
        check_vectors(raw.twist.twist.linear, expected_v)
        check_vectors(raw.twist.twist.angular, air_rotation.inv().apply(air_angular))
        check_vectors(stamped(streams_out['aerial_gravity'], scan_time).vector,
                      air_rotation.inv().apply([0., 0., -9.81]))
        check_vectors(stamped(streams_out['aerial_aligned'], scan_time).twist.twist.linear, expected_v)

        # A second scan proves interpolation affects the actual relative
        # position and orientation, rather than only initializing the origin.
        time.sleep(.2)
        next_rotation = Rotation.from_euler('xyz', [-.05, .15, -.1])
        end_time = rospy.Time.now() - rospy.Duration(.05)
        start_time = end_time - rospy.Duration(.1)
        next_scan = start_time + rospy.Duration(.05)
        for stamp, position in ((start_time, [2., 4., 5.]), (end_time, [2.2, 4.4, 5.2])):
            gt = Odometry(header=Header(stamp=stamp, frame_id='world'), child_frame_id='drone_body')
            gt.pose.pose = pose(position, next_rotation)
            gt.twist.twist = twist(air_linear, air_angular)
            air_gt.publish(gt)
        time.sleep(.1)
        air_cloud.publish(cloud(next_scan, 'drone/velodyne'))
        wait_for(lambda: stamped(streams_out['aerial_aligned'], next_scan) is not None)
        raw = stamped(streams_out['aerial_raw'], next_scan)
        first_sensor = np.array([1.1, 2.2, 3.1]) + air_rotation.apply(air_offset)
        next_sensor = np.array([2.1, 4.2, 5.1]) + next_rotation.apply(air_offset)
        check_vectors(raw.pose.pose.position, air_rotation.inv().apply(next_sensor - first_sensor))
        check_rotation(raw.pose.pose.orientation, air_rotation.inv() * next_rotation)

        # Exercise the real aerial navigation node's sensor-to-BODY velocity
        # conversion with a rotating, translating body. Its published twist is
        # in the BODY child frame while flight dynamics use map-frame velocity.
        air_origin.publish(Header(seq=1, stamp=rospy.Time.now(), frame_id='drone/map'))
        time.sleep(.1)
        body_linear = np.array([.3, -.2, .1])
        body_angular = np.array([.25, 0., 0.])
        sensor_to_body = np.array([0., 0., .2])
        start_wall = time.monotonic()
        last_stamp = None
        expected_body_velocity = None
        for _ in range(12):
            elapsed = time.monotonic() - start_wall
            body_rotation = Rotation.from_rotvec(body_angular * elapsed)
            body_position = np.array([0., 0., 2.]) + body_linear * elapsed
            world_offset = body_rotation.apply(sensor_to_body)
            sensor_position = body_position - world_offset
            sensor_world_velocity = body_linear - np.cross(body_angular, world_offset)
            sensor_child_velocity = body_rotation.inv().apply(sensor_world_velocity)
            child_angular = body_rotation.inv().apply(body_angular)
            last_stamp = rospy.Time.now()
            odom = Odometry(header=Header(stamp=last_stamp, frame_id='drone/map'),
                            child_frame_id='drone/velodyne')
            odom.pose.pose = pose(sensor_position, body_rotation)
            odom.twist.twist = twist(sensor_child_velocity, child_angular)
            expected_body_velocity = body_rotation.inv().apply(body_linear)
            air_state.publish(odom)
            time.sleep(.1)
        wait_for(lambda: stamped(streams_out['aerial_body'], last_stamp) is not None)
        body = stamped(streams_out['aerial_body'], last_stamp)
        assert body.child_frame_id == 'drone/drone_body'
        check_vectors(body.twist.twist.linear, expected_body_velocity)
        check_vectors(body.twist.twist.angular, child_angular)

        import json
        for key in ('ground_status', 'aerial_status'):
            wait_for(lambda: any(json.loads(status.data).get('GT_used') and
                                 json.loads(status.data).get('gt_odometry_configured') and
                                 json.loads(status.data).get('gt_gravity_configured')
                                 for status in streams_out[key]))
        print('PASS: GT ground/aerial pose, sensor/BODY twist, GT frame basis, cloud alignment and stale-ground-state hold')
    finally:
        for process in reversed(children):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
        for process in reversed(children):
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3)
        for stream in streams:
            stream.close()


if __name__ == '__main__':
    main()
