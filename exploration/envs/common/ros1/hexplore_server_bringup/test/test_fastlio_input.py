#!/usr/bin/env python3
"""Synthetic ROS input test; no Gazebo, robot commands, or GT are involved."""
import time
import unittest
import rospy
import rostest
from sensor_msgs.msg import Imu, PointCloud2, PointField
from sensor_msgs import point_cloud2
from std_msgs.msg import Header
from rosgraph_msgs.msg import Clock


class InputContract(unittest.TestCase):
    def test_stationary_start_and_snapshot_contract(self):
        clouds, imus = [], []
        cloud_sub = rospy.Subscriber('/finite_cloud', PointCloud2, clouds.append, queue_size=10)
        imu_sub = rospy.Subscriber('/admitted_imu', Imu, imus.append, queue_size=200)
        cloud_pub = rospy.Publisher('/raw_cloud', PointCloud2, queue_size=10)
        imu_pub = rospy.Publisher('/raw_imu', Imu, queue_size=200)
        clock_pub = rospy.Publisher('/clock', Clock, queue_size=10, latch=True)
        end = time.monotonic()+5
        while time.monotonic()<end and (not cloud_pub.get_num_connections() or not imu_pub.get_num_connections()):
            time.sleep(.01)
        self.assertGreater(cloud_pub.get_num_connections(), 0)
        self.assertGreater(imu_pub.get_num_connections(), 0)
        fields=[PointField(n, i*4, PointField.FLOAT32, 1) for i,n in enumerate(('x','y','z','intensity'))]
        current = [100.0]

        def clock_at(stamp):
            current[0] = stamp
            clock_pub.publish(Clock(clock=rospy.Time.from_sec(stamp)))
            time.sleep(.005)

        def cloud_at(stamp=None):
            header=Header(stamp=rospy.Time.from_sec(current[0] if stamp is None else stamp),
                          frame_id='robot/velodyne')
            cloud=point_cloud2.create_cloud(header,fields,
                                           [(1,2,3,4),(float('nan'),1,1,1),(5,6,7,8)])
            cloud_pub.publish(cloud)
            time.sleep(.03)
            return header

        def emit_imu(stamp, az=9.81, wz=0., receipt=None):
            clock_at(stamp if receipt is None else receipt)
            m=Imu();m.header=Header(stamp=rospy.Time.from_sec(stamp),frame_id='robot/velodyne')
            m.orientation.w=1.;m.linear_acceleration.z=az;m.angular_velocity.z=wz
            imu_pub.publish(m);time.sleep(.005)

        def interval(start, count, vibration=False, clock_lag=False):
            for i in range(count):
                stamp = start+i*.01
                emit_imu(stamp, 9.81+(1.5 if i%2 else -1.5) if vibration else 9.81,
                         receipt=stamp-.004 if clock_lag and i%3 == 0 else stamp)

        def assert_closed():
            cloud_at()
            self.assertEqual(len(imus),0)
            self.assertEqual(len(clouds),0)

        # Missing AND false readiness are fail-closed, even with ample IMU.
        if rospy.has_param('/test_spawn_ready'):
            rospy.delete_param('/test_spawn_ready')
        interval(100.,111)
        assert_closed()
        rospy.set_param('/test_spawn_ready',False)
        interval(101.2,20)
        assert_closed()

        # Spawn is now observed at102.0. Samples before105.0 must not count
        # toward stationarity even when every one looks perfectly static.
        rospy.set_param('/test_spawn_ready',True)
        interval(102.,300)
        assert_closed()
        interval(105.,51)
        assert_closed()

        # Rotation, free-fall and a sensor gap each restart the continuous
        # interval; the preceding half-second cannot be reused afterward.
        emit_imu(105.51,wz=.2)
        interval(105.52,51)
        assert_closed()
        emit_imu(106.03,az=.0002)  # Nonzero Gazebo-like noise during free fall.
        interval(106.04,51)
        assert_closed()
        interval(106.65,100)
        assert_closed()

        # Stale/future samples cannot count or leak through. A rejected
        # sample also invalidates the not-yet-complete admission interval.
        emit_imu(107.0,receipt=107.65)
        emit_imu(108.5,receipt=107.66)
        interval(107.67,100,vibration=True,clock_lag=True)
        assert_closed()

        # Static ground-contact vibration may exceed a per-sample g tolerance;
        # its measured interval mean remains gravity and must initialize.
        emit_imu(108.67,receipt=108.666)
        assert_closed()  # The last sample is waiting for its source time.
        emit_imu(108.68)
        header=cloud_at()
        end=time.monotonic()+2
        while time.monotonic()<end and not clouds:time.sleep(.01)
        self.assertTrue(imus);self.assertTrue(clouds)
        self.assertGreaterEqual(imus[0].header.stamp.to_sec(),108.67)
        output=clouds[-1]
        self.assertEqual(output.header.stamp,header.stamp)
        self.assertEqual(output.header.frame_id,header.frame_id)
        self.assertTrue(output.is_dense)
        self.assertEqual(list(point_cloud2.read_points(output,field_names=('x','y','z','intensity'))),
                         [(1.,2.,3.,4.),(5.,6.,7.,8.)])
        # A queued pre-admission scan cannot become FAST-LIO's first scan.
        cloud_count=len(clouds)
        cloud_at(108.5)
        self.assertEqual(len(clouds),cloud_count)
        # After initialization, movement must not pause or alter IMU samples.
        emit_imu(108.70,8.,.7)
        end=time.monotonic()+2
        while time.monotonic()<end and imus[-1].header.stamp.to_sec()!=108.70:time.sleep(.01)
        self.assertEqual(imus[-1].header.stamp.to_sec(),108.70)
        self.assertEqual(imus[-1].linear_acceleration.z,8.)
        self.assertEqual(imus[-1].angular_velocity.z,.7)

        # After admission, independent /clock and sensor callback ordering
        # must not introduce a new cutoff. Preserve both streams when their
        # source header is 10ms ahead of the most recently delivered /clock.
        emit_imu(108.72,8.1,.8,receipt=108.71)
        expected_stamp=rospy.Time.from_sec(108.72)
        end=time.monotonic()+2
        while time.monotonic()<end and imus[-1].header.stamp!=expected_stamp:time.sleep(.01)
        self.assertEqual(imus[-1].header.stamp,expected_stamp)
        self.assertEqual(imus[-1].linear_acceleration.z,8.1)
        self.assertEqual(imus[-1].angular_velocity.z,.8)
        header=cloud_at(108.72)
        self.assertEqual(clouds[-1].header.stamp,header.stamp)

        # The source remains monotonic but receipt is now >0.5s later. The
        # startup age gate must not discard ordinary runtime sensor samples.
        emit_imu(108.73,8.2,.9,receipt=110.)
        expected_stamp=rospy.Time.from_sec(108.73)
        end=time.monotonic()+2
        while time.monotonic()<end and imus[-1].header.stamp!=expected_stamp:time.sleep(.01)
        self.assertEqual(imus[-1].header.stamp,expected_stamp)
        self.assertEqual(imus[-1].linear_acceleration.z,8.2)
        self.assertEqual(imus[-1].angular_velocity.z,.9)
        header=cloud_at(108.73)
        self.assertEqual(clouds[-1].header.stamp,header.stamp)

        # Avia publishes XYZ without intensity. Close wall returns must survive
        # the 0.1 m near-sensor mask; an origin/self return and NaN must not.
        # The former ANYmal-wide 0.8 m mask dropped every wall point here.
        wall_header=Header(stamp=rospy.Time.from_sec(108.74),frame_id='robot/velodyne')
        wall=[(.25,0.,0.),(.3,.1,-.1),(.59,-.05,.05)]
        xyz_cloud=point_cloud2.create_cloud(wall_header,fields[:3],
                     wall+[(0.,0.,0.),(.05,0.,0.),(float('nan'),0.,0.)])
        cloud_pub.publish(xyz_cloud)
        end=time.monotonic()+2
        while time.monotonic()<end and clouds[-1].header.stamp!=wall_header.stamp:time.sleep(.01)
        self.assertEqual(clouds[-1].header.stamp,wall_header.stamp)
        wall_output=list(point_cloud2.read_points(clouds[-1],field_names=('x','y','z','intensity')))
        self.assertEqual(len(wall_output),len(wall))
        for actual,expected in zip(wall_output,wall):
            for value,target in zip(actual[:3],expected):self.assertAlmostEqual(value,target,places=6)
            self.assertEqual(actual[3],0.)
        del cloud_sub, imu_sub


if __name__=='__main__':
    rospy.init_node('fastlio_input_contract')
    rostest.rosrun('hexplore_server_bringup','fastlio_input_contract',InputContract)
